/**
 * @file    main.c
 * @author  Milica Mihailovic
 * @date    2026
 * @brief   SRV Project
 *
 * Template to be used for lab work and projects
 */

/* Standard includes. */
#include <stdio.h>
#include <stdlib.h>

/* FreeRTOS includes. */

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "queue.h"
#include "timers.h"

/* Hardware includes. */
#include "msp430.h"

/* User's includes */
#include "ETF5529_HAL/hal_ETF_5529.h"

/** delay used for task synchronization */
//#define mainTASK_SYNC_DELAY     ( pdMS_TO_TICKS( 100 ) )		// ( ( ( TickType_t ) 100 ) / portTICK_PERIOD_MS )

/** priorities **/
#define mainTASK1_PRIO          ( 3 ) // ADC
#define mainTASK2_PRIO          ( 2 ) // UART
#define mainTASK3_PRIO          ( 4 ) // buttons
#define mainDIODE_PRIO          ( 2 ) // diodes

/** defines **/
#define mainADC_PERIOD_MS       ( 1500 )
#define mainAVG_SAMPLES         ( 4 )
#define mainQUEUET1_LEN         ( 4 ) // 2*(A0_msg+A1_msg)
#define mainQUEUET2_LEN         ( 4 ) // 2*(limit+button_info)
#define mainTHRESHOLD_INIT      ( 2048 ) // half
#define mainMAX_THRESHOLD 4095

/** structs **/

//message type for Task 2
typedef enum {
    MSG_THRESHOLD = 0,
    MSG_BTN_INC,
    MSG_BTN_DEC
} eMsgType_t;

//message structure
typedef struct {
    eMsgType_t  type;
    uint16_t    value;
} eMsgStructure_t; 

//ADC message
typedef struct {
    uint8_t  channel;   // 0=A0, 1=A1 
    uint16_t value;     // 12-bit ADC value 
} eADCMsg_t;

/* FreeRTOS objects */
static QueueHandle_t        xQueueT1;
static QueueHandle_t        xQueueT2;
static SemaphoreHandle_t    xSemQ1; //binary semaphore after Q1 to signalize xTask1 new ADC Info
static SemaphoreHandle_t    xSemButton;
static SemaphoreHandle_t    xMutex;
static TimerHandle_t        xADCTimer;
static TaskHandle_t         xDiodeTaskHandle;

// global variables for averageValues of ADC channels, guarded by mutex
static volatile uint16_t    g_avgA0 = 0;
static volatile uint16_t    g_avgA1 = 0;

//limit
static uint16_t             g_threshold = mainTHRESHOLD_INIT;

//functions
static void prvSetupHardware( void );
static void prvTask1Function( void *pvParameters ); //ADC + average
static void prvTask2Function( void *pvParameters ); //UART + limit
static void prvTask3Function( void *pvParameters ); //Buttons
static void DiodeProcessing( void *pvParameters ); //according to limit toggle diodes


/* Helper functions for sending string*/
static void vSendString( const char *str )
{
    while ( *str ) {
        while ( !( UCA1IFG & UCTXIFG ) );
        UCA1TXBUF = *str++;
    }
}

/* Parsing - uint16 to str*/
static void vU16ToStr( uint16_t val, char *buf )
{
    char    tmp[5];
    uint8_t len = 0, i;
    if ( val == 0 ) { buf[0] = '0'; buf[1] = '\0'; return; }
    while ( val > 0 ) { tmp[len++] = (char)( '0' + val % 10 ); val /= 10; }
    for ( i = 0; i < len; i++ ) buf[i] = tmp[len - 1 - i];
    buf[len] = '\0';
}

/**
 * @brief Task1
 * ADC Interrupt sends a message with information with channel and value, 
 * for both channels is stored last 4 samples and is calculated average value
 * every new sample is signalized via binary semaphore xSemQ1 and the average value 
 * is written to a global variables g_avgA0 AND G_avgA1 which are guarded by mutex according to the task
 */

 static void prvTask1Function( void *pvParameters )
{
    eADCMsg_t msg;  // channel + value
    uint16_t sampA0[mainAVG_SAMPLES] = {0}; // last 4 samples of A0
    uint16_t sampA1[mainAVG_SAMPLES] = {0}; // last 4 samples of A1
    uint8_t  idxA0 = 0, idxA1 = 0; 
    uint8_t  cntA0 = 0, cntA1 = 0;
    uint32_t sumA0 = 0, sumA1 = 0;

    for ( ;; ) {
        // take binary semaphore when new message has been put to queue -- required for my project (D=1)
        xSemaphoreTake( xSemQ1, portMAX_DELAY );

        // Read message from Q1, process message and update average value 
        while ( xQueueReceive( xQueueT1, &msg, 0 ) == pdTRUE ) {
            if ( msg.channel == 0 ) { //A0
                sumA0 -= sampA0[idxA0]; //remove the oldest sample
                sampA0[idxA0] = msg.value;
                sumA0 += msg.value;
                idxA0 = ( idxA0 + 1 ) % mainAVG_SAMPLES;
                if ( cntA0 < mainAVG_SAMPLES ) cntA0++;

                // take mutex and write g_avgA0
                xSemaphoreTake( xMutex, portMAX_DELAY );
                g_avgA0 = (uint16_t)( sumA0 / cntA0 );
                xSemaphoreGive( xMutex );
            } else {
                sumA1 -= sampA1[idxA1]; //A1
                sampA1[idxA1] = msg.value;
                sumA1 += msg.value;
                idxA1 = ( idxA1 + 1 ) % mainAVG_SAMPLES;
                if ( cntA1 < mainAVG_SAMPLES ) cntA1++;

                //take mutex and write g_avgA1
                xSemaphoreTake( xMutex, portMAX_DELAY );
                g_avgA1 = (uint16_t)( sumA1 / cntA1 );
                xSemaphoreGive( xMutex );
            }
        }
    }
}

/**
 * @brief Task2
 * From UART is received new limit or new limit is updated if one of the buttons is pressed to inc/dec value
 * Only this task updates the value of the threshold, this task takes mutex and reads the average values of both channel 
 * and is responsible to determing which diode should be turned on or off and via notify() notifies DiodeProcessing task 
 * to update the states of the diodes. Also this task sends to UART information about diode states and threshold.
 * For UART processing helper functions are created to parse char by char
 */

 static void prvTask2Function( void *pvParameters )
{
    eMsgStructure_t  msg;
    uint16_t    avgA0, avgA1;
    uint8_t     ledA0, ledA1;
    uint32_t    ulLedState;
    char        numBuf[6];

    for ( ;; ) {
        xQueueReceive( xQueueT2, &msg, portMAX_DELAY );

        // update limit
        switch ( msg.type ) {
            case MSG_THRESHOLD:
                g_threshold = ( msg.value <= mainMAX_THRESHOLD ) ? msg.value : mainMAX_THRESHOLD; //max is 2^12 - 1
                break;
            case MSG_BTN_INC:
                if ( g_threshold < mainMAX_THRESHOLD ) g_threshold++;
                break;
            case MSG_BTN_DEC:
                if ( g_threshold > 0 ) g_threshold--;
                break;
        }

        // read average values
        xSemaphoreTake( xMutex, portMAX_DELAY );
        avgA0 = g_avgA0;
        avgA1 = g_avgA1;
        xSemaphoreGive( xMutex );

        // F=0: if the avgA0 or avgA1 is greater than limit, turn the diode on
        ledA0 = ( avgA0 > g_threshold ) ? 1 : 0;
        ledA1 = ( avgA1 > g_threshold ) ? 1 : 0;

        /* Salji stanje dioda xDiodeTask-u */
        ulLedState = ( ledA0 ? LED3 : 0 )
                   | ( ledA1 ? LED4 : 0 );
        xTaskNotify( xDiodeTaskHandle, ulLedState, eSetValueWithOverwrite ); //notifies DiodeProcessing() to update the diode 

        /* UART out: "L:XXXX A0:XXXX(ON/OFF) A1:XXXX(ON/OFF)\r\n" */
        vSendString( "L:" );
        vU16ToStr( g_threshold, numBuf );
        vSendString( numBuf );

        vSendString( " A0:" );
        vU16ToStr( avgA0, numBuf );
        vSendString( numBuf );
        vSendString( ledA0 ? "(ON)" : "(OFF)" );

        vSendString( " A1:" );
        vU16ToStr( avgA1, numBuf );
        vSendString( numBuf );
        vSendString( ledA1 ? "(ON)\r\n" : "(OFF)\r\n" );
    }
}

/**
 * @brief Task3
 * debounce buttons and send information about inc and dec to Task2 to update limit
 */

static void prvTask3Function( void *pvParameters )
{
    eMsgStructure_t msg;
    uint8_t         pins;
    msg.value = 0;
 
    for ( ;; ) {
        xSemaphoreTake( xSemButton, portMAX_DELAY );
        vTaskDelay( pdMS_TO_TICKS( 25 ) );
 
        pins = P1IN;
 
        if ( ( pins & 0x10 ) == 0 ) {
            msg.type = MSG_BTN_INC;
            xQueueSend( xQueueT2, &msg, 0 );
        } else if ( ( pins & 0x20 ) == 0 ) {
            msg.type = MSG_BTN_DEC;
            xQueueSend( xQueueT2, &msg, 0 );
        }
 
        P1IFG &= ~0x30;
    }
}


/**
 * @brief Diode Processing
 * According to sent state via Task2 when notified toggle diodes
 */
static void DiodeProcessing( void *pvParameters )
{
    uint32_t ulState;

    for ( ;; ) {
        xTaskNotifyWait( 0, 0xFFFFFFFFUL, &ulState, portMAX_DELAY );

        if ( ulState & LED3 ) halSET_LED( LED3 ); else halCLR_LED( LED3 );
        if ( ulState & LED4 ) halSET_LED( LED4 ); else halCLR_LED( LED4 );
    }
}

/* ADC Timer*/
 static void vADCTimerCallback( TimerHandle_t xTimer )
{
    ADC12CTL0 |= ADC12SC;
}


/**
 * @brief main function
 */

void main( void )
{
    prvSetupHardware();

    xQueueT1   = xQueueCreate( mainQUEUET1_LEN, sizeof( eADCMsg_t ) );
    xQueueT2   = xQueueCreate( mainQUEUET2_LEN, sizeof( eMsgStructure_t ) );
    xSemQ1    = xSemaphoreCreateBinary();
    xSemButton = xSemaphoreCreateBinary();
    xMutex     = xSemaphoreCreateMutex();

    xTaskCreate( prvTask1Function,    "xTask1", configMINIMAL_STACK_SIZE,     NULL, mainTASK1_PRIO, NULL              );
    xTaskCreate( prvTask2Function,    "xTask2", configMINIMAL_STACK_SIZE * 2, NULL, mainTASK2_PRIO, NULL              );
    xTaskCreate( prvTask3Function,    "xTask3", configMINIMAL_STACK_SIZE,     NULL, mainTASK3_PRIO, NULL              );
    xTaskCreate( DiodeProcessing,"Diode", configMINIMAL_STACK_SIZE,     NULL, mainDIODE_PRIO, &xDiodeTaskHandle );

    xADCTimer = xTimerCreate( "ADCTimer", pdMS_TO_TICKS( mainADC_PERIOD_MS ), pdTRUE, 0, vADCTimerCallback );
    xTimerStart( xADCTimer, 0 );

    vTaskStartScheduler();
    for ( ;; );
}

static void prvSetupHardware( void )
{
    taskDISABLE_INTERRUPTS();

    WDTCTL = WDTPW + WDTHOLD;
    hal430SetSystemClock( configCPU_CLOCK_HZ, configLFXT_CLOCK_HZ );

    /* Buttons S1=SW3(P1.4), S2=SW4(P1.5) */
    P1DIR &= ~0x30;
    P1REN |=  0x30;
    P1OUT |=  0x30;
    P1IE  |=  0x30;
    P1IFG &= ~0x30;
    P1IES |=  0x30;

    /* ADC: A0 and A1, SHP, MSC */
    P6SEL      |= 0x03;
    ADC12CTL0   = ADC12SHT0_2 + ADC12ON + ADC12MSC;
    ADC12CTL1   = ADC12SHP + ADC12CONSEQ_1;
    ADC12MCTL0  = ADC12INCH_0;
    ADC12MCTL1  = ADC12INCH_1 + ADC12EOS;
    ADC12IE     = ADC12IE1;
    ADC12CTL0  |= ADC12ENC;

    /* UART: 9600 8N1, SMCLK 1MHz */
    P4SEL   |= BIT4 + BIT5;
    UCA1CTL1 |= UCSWRST;
    UCA1CTL1 |= UCSSEL_2;
    UCA1BRW   = 1041;
    UCA1MCTL |= UCBRS_6 + UCBRF_0;
    UCA1CTL1 &= ~UCSWRST;
    UCA1IE   |= UCRXIE;

    vHALInitLED();
    taskENABLE_INTERRUPTS();
}

//  ISR: ADC12 – smesta oba kanala u xQueueT1, daje xSemADC          
void __attribute__ ( ( interrupt( ADC12_VECTOR ) ) ) vADC12ISR( void )
{
    BaseType_t  xHigherPriorityTaskWoken = pdFALSE;
    eADCMsg_t    msg;

    if ( ADC12IFG & ADC12IFG1 ) {
        msg.channel = 0; msg.value = ADC12MEM0 & 0x0FFF;
        xQueueSendFromISR( xQueueT1, &msg, &xHigherPriorityTaskWoken );
        msg.channel = 1; msg.value = ADC12MEM1 & 0x0FFF;
        xQueueSendFromISR( xQueueT1, &msg, &xHigherPriorityTaskWoken );
        xSemaphoreGiveFromISR( xSemQ1, &xHigherPriorityTaskWoken );
    }
    ADC12IFG = 0;
    portYIELD_FROM_ISR( xHigherPriorityTaskWoken );
}

//  ISR: PORT1 – Buttons
void __attribute__ ( ( interrupt( PORT1_VECTOR ) ) ) vPORT1ISR( void )
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if ( ( P1IFG & 0x10 ) || ( P1IFG & 0x20 ) ) {
        xSemaphoreGiveFromISR( xSemButton, &xHigherPriorityTaskWoken );
    }
    P1IFG &= ~0x30;
    portYIELD_FROM_ISR( xHigherPriorityTaskWoken );
}

//  ISR: UART RX 
void __attribute__ ( ( interrupt( USCI_A1_VECTOR ) ) ) vUSCIA1ISR( void )
{
    BaseType_t  xHigherPriorityTaskWoken = pdFALSE;
    static uint16_t rxVal = 0;
    static uint8_t  rxHasDigit = 0;
    char c;

    if ( UCA1IFG & UCRXIFG ) {
        c = (char)UCA1RXBUF;
        if ( c == '\r' || c == '\n' ) {
            if ( rxHasDigit ) {
                eMsgStructure_t msg = { MSG_THRESHOLD, rxVal };
                xQueueSendFromISR( xQueueT2, &msg, &xHigherPriorityTaskWoken );
                rxVal = 0;
                rxHasDigit = 0;
            }
        } else if ( c >= '0' && c <= '9' ) {
            rxVal = rxVal * 10u + (uint16_t)( c - '0' );
            if ( rxVal > 4095u ) rxVal = 4095u;
            rxHasDigit = 1;
        }
    }
    portYIELD_FROM_ISR( xHigherPriorityTaskWoken );
}

