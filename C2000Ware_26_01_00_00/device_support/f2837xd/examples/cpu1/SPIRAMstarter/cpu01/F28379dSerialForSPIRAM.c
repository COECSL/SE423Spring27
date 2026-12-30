/* SERIAL.C: This code is designed to act as a low-level serial driver for
    higher-level programming.  Ideally, one could simply call init_serial()
    to initialize the serial port, then use serial_send("data", 4) to send
    an array of data (8-bit unsigned character strings).

    WRITTEN BY : Paul Miller <pamiller@uiuc.edu>
    $Id: serial.c,v 1.4 2003/08/08 16:08:56 paul Exp $
 */
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>
#include <limits.h>

#include "F28x_Project.h"     // Device Headerfile and Examples Include File
#include <buffer.h>
#include <F28379dSerialForSPIRAM.h>
#include <F2837xD_sci.h>
#include "SpiRAM.h"
#include "LEDPatterns.h"
#include "F2837xD_SWPrioritizedIsrLevels.h"

serialSCIA_t SerialA;
serialSCIB_t SerialB; 
serialSCIC_t SerialC;
serialSCID_t SerialD;

// Maybe add these if using ESP8266
//extern float turn;
//extern uint16_t UARTPrint;
char RXAdata = 0;
char RXBdata = 0;
char RXCdata = 0;
char RXDdata = 0;
uint32_t numRXA = 0;
uint32_t numRXB = 0;
uint32_t numRXC = 0;
uint32_t numRXD = 0;

int16_t ESP8266whichcommand = 0;
int16_t ESP8266insidecommands = 0;
char sendto8266[99];
char send8266Command[64];
int16_t send8266CommandSize = 0;
int16_t sendingto8266 = 0;
int16_t sendtoSize = 0;

uint16_t COMB_state = 0;
uint16_t COMBLSB = 0;
uint16_t received_CAM_countThreshold1 = 0;
uint16_t NewCAMDataThreshold1 = 0;  // Flag new data
CAMRecFloats_t DataFromCameraThreshold1;
float fromCAMvaluesThreshold1[CAMNUM_FROM_FLOATS];
uint16_t received_CAM_countThreshold2 = 0;
uint16_t NewCAMDataThreshold2 = 0;  // Flag new data
CAMRecFloats_t DataFromCameraThreshold2;
float fromCAMvaluesThreshold2[CAMNUM_FROM_FLOATS];

uint16_t received_CAM_countAprilTag1 = 0;
uint16_t NewCAMDataAprilTag1 = 0;  // Flag new data
CAMRecFloats_t DataFromCameraAprilTag1;
float fromCAMvaluesAprilTag1[CAMNUM_FROM_FLOATS];

uint16_t tempLSB = 0;
PYRecFloats_t DataFromPython;
PYSendFloats_t DataToPython;
uint16_t received_PY_count = 0;
uint16_t NewPYData = 0;
char PYsenddata[PYNUM_TOFROM_FLOATS*4+2];
float fromPYvalues[PYNUM_TOFROM_FLOATS];

CMDRecFloats_t DataFromLinuxCMD;
uint16_t received_CMD_count = 0;
uint16_t newLinuxCommands = 0;
float LinuxCommands[CMDNUM_FROM_FLOATS];
uint16_t com_state = 0;//the state of receive from pi (SCID)

uint16_t new_optitrack = 0;
float Optitrackdata[OPTITRACKDATASIZE];  // x, y, heading, trackableID, framecount
uint16_t received_opti_count = 0;//the count for receiving optitrack data
optiData_t optirx;

char path_received[81];
int16_t received_path_count = 0;
int16_t newAstarPath = 0;


float myfloat1=0;
//float myfloat2=0;
int16_t collect = 0;
char gusarray[50];
int16_t g = 0;
char debug_array[100];
int16_t debugi = 0;
char sendback[10];
char past4[4] = {'\0','\0','\0','\0'};

// for SerialA
uint16_t init_serialSCIA(serialSCIA_t *s, uint32_t baud)
{
    volatile struct SCI_REGS *sci;
    uint32_t clk;

    if (s == &SerialA) {
        sci = &SciaRegs;
        s->sci = sci;
        
        init_bufferSCIA(&s->TX);

        GPIO_SetupPinMux(43, GPIO_MUX_CPU1, 0);
        GPIO_SetupPinOptions(43, GPIO_INPUT, GPIO_PULLUP);
        GPIO_SetupPinMux(42, GPIO_MUX_CPU1, 0);
        GPIO_SetupPinOptions(42, GPIO_OUTPUT, GPIO_PUSHPULL);

    } else {
        return 1;
    }

    /* init for standard baud,8N1 comm */
    sci->SCICTL1.bit.SWRESET = 0;       // init SCI state machines and opt flags
    sci->SCICCR.all = 0x0;
    sci->SCICTL1.all = 0x0;
    sci->SCICTL2.all = 0x0;
    sci->SCIPRI.all = 0x0;
    clk = LSPCLK_HZ;                    // set baud rate
    clk /= baud*8;
    clk--;
    sci->SCILBAUD.all = clk & 0xFF;
    sci->SCIHBAUD.all = (clk >> 8) & 0xFF;

    sci->SCICCR.bit.SCICHAR = 0x7;      // (8) 8 bits per character
    sci->SCICCR.bit.PARITYENA = 0;      // (N) disable party calculation
    sci->SCICCR.bit.STOPBITS = 0;       // (1) transmit 1 stop bit
    sci->SCICCR.bit.LOOPBKENA = 0;      // disable loopback test
    sci->SCICCR.bit.ADDRIDLE_MODE = 0;  // idle-line mode (non-multiprocessor SCI comm)

    sci->SCIFFCT.bit.FFTXDLY = 0;       // TX: zero-delay

    sci->SCIFFTX.bit.SCIFFENA = 1;      // enable SCI fifo enhancements
    sci->SCIFFTX.bit.TXFIFORESET = 0;
    sci->SCIFFTX.bit.TXFFIL = 0x0;// TX: fifo interrupt at all levels   ???? is this correct
    sci->SCIFFTX.bit.TXFFINTCLR = 1;  // TX: clear interrupt flag
    sci->SCIFFTX.bit.TXFFIENA = 0;      // TX: disable fifo interrupt
    sci->SCIFFTX.bit.TXFIFORESET = 1;

    sci->SCIFFRX.bit.RXFIFORESET = 0;   // RX: fifo reset
    sci->SCIFFRX.bit.RXFFINTCLR = 1;    // RX: clear interrupt flag
    sci->SCIFFRX.bit.RXFFIENA = 1;      // RX: enable fifo interrupt
    sci->SCIFFRX.bit.RXFFIL = 0x1;      // RX: fifo interrupt
    sci->SCIFFRX.bit.RXFIFORESET = 1;   // RX: re-enable fifo

    sci->SCICTL2.bit.RXBKINTENA = 0;    // disable receiver/error interrupt
    sci->SCICTL2.bit.TXINTENA = 0;      // disable transmitter interrupt

    sci->SCICTL1.bit.TXWAKE = 0;
    sci->SCICTL1.bit.SLEEP = 0;         // disable sleep mode
    sci->SCICTL1.bit.RXENA = 1;         // enable SCI receiver
    sci->SCICTL1.bit.RXERRINTENA = 0;   // disable receive error interrupt
    sci->SCICTL1.bit.TXENA = 1;         // enable SCI transmitter
    sci->SCICTL1.bit.SWRESET = 1;       // re-enable SCI

    /* enable PIE interrupts */
    if (s == &SerialA) {
        PieCtrlRegs.PIEIER9.bit.INTx1 = 1;
        PieCtrlRegs.PIEIER9.bit.INTx2 = 1;
        IER |= (M_INT9);
        PieCtrlRegs.PIEACK.all = (PIEACK_GROUP9);
        GPIO_SetupPinMux(43, GPIO_MUX_CPU1, 15);
        GPIO_SetupPinOptions(43, GPIO_INPUT, GPIO_PULLUP);
        GPIO_SetupPinMux(42, GPIO_MUX_CPU1, 15);
        GPIO_SetupPinOptions(42, GPIO_OUTPUT, GPIO_PUSHPULL);

    }

    return 0;
}

void uninit_serialSCIA(serialSCIA_t *s)
{
    volatile struct SCI_REGS *sci = s->sci;

    /* disable PIE interrupts */
    if (s == &SerialA) {
        PieCtrlRegs.PIEIER9.bit.INTx1 = 0;
        PieCtrlRegs.PIEIER9.bit.INTx2 = 0;
        IER &= ~M_INT9;
    }
    sci->SCICTL1.bit.RXERRINTENA = 0;   // disable receive error interrupt
    sci->SCICTL2.bit.RXBKINTENA = 0;    // disable receiver/error interrupt
    sci->SCICTL2.bit.TXINTENA = 0;      // disable transmitter interrupt

    sci->SCICTL1.bit.RXENA = 0;         // disable SCI receiver
    sci->SCICTL1.bit.TXENA = 0;         // disable SCI transmitter
}



/***************************************************************************
 * SERIAL_SEND()
 *
 * "User level" function to send data via serial.  Return value is the
 * length of data successfully copied to the TX buffer.
 ***************************************************************************/
uint16_t serial_sendSCIA(serialSCIA_t *s, char *data, uint16_t len)
{
    uint16_t i = 0;
    if (len && s->TX.size < BUF_SIZESCIA) {
        for (i = 0; i < len; i++) {
            if (buf_writeSCIA_1(&s->TX, data[i] & 0x00FF) != 0) break;
        }
        s->sci->SCIFFTX.bit.TXFFINTCLR = 1;  // TX: clear interrupt flag
        s->sci->SCIFFTX.bit.TXFFIENA = 1;       // TX: enable fifo interrupt
    }
    return i;
}

// For SerialB
uint16_t init_serialSCIB(serialSCIB_t *s, uint32_t baud)
{
    volatile struct SCI_REGS *sci;
    uint32_t clk;

    if (s == &SerialB) {
        sci = &ScibRegs;
        s->sci = sci;
        
        init_bufferSCIB(&s->TX);

        GPIO_SetupPinMux(11, GPIO_MUX_CPU1, 0);
        GPIO_SetupPinOptions(11, GPIO_INPUT, GPIO_PULLUP);
        GPIO_SetupPinMux(10, GPIO_MUX_CPU1, 0);
        GPIO_SetupPinOptions(10, GPIO_OUTPUT, GPIO_PUSHPULL);


    } else {
        return 1;
    }

    /* init for standard baud,8N1 comm */
    sci->SCICTL1.bit.SWRESET = 0;       // init SCI state machines and opt flags
    sci->SCICCR.all = 0x0;
    sci->SCICTL1.all = 0x0;
    sci->SCICTL2.all = 0x0;
    sci->SCIPRI.all = 0x0;
    clk = LSPCLK_HZ;                    // set baud rate
    clk /= baud*8;
    clk--;
    sci->SCILBAUD.all = clk & 0xFF;
    sci->SCIHBAUD.all = (clk >> 8) & 0xFF;

    sci->SCICCR.bit.SCICHAR = 0x7;      // (8) 8 bits per character
    sci->SCICCR.bit.PARITYENA = 0;      // (N) disable party calculation
    sci->SCICCR.bit.STOPBITS = 0;       // (1) transmit 1 stop bit
    sci->SCICCR.bit.LOOPBKENA = 0;      // disable loopback test
    sci->SCICCR.bit.ADDRIDLE_MODE = 0;  // idle-line mode (non-multiprocessor SCI comm)

    sci->SCIFFCT.bit.FFTXDLY = 0;       // TX: zero-delay

    sci->SCIFFTX.bit.SCIFFENA = 1;      // enable SCI fifo enhancements
    sci->SCIFFTX.bit.TXFIFORESET = 0;
    sci->SCIFFTX.bit.TXFFIL = 0x0;// TX: fifo interrupt at all levels   ???? is this correct
    sci->SCIFFTX.bit.TXFFINTCLR = 1;  // TX: clear interrupt flag
    sci->SCIFFTX.bit.TXFFIENA = 0;      // TX: disable fifo interrupt
    sci->SCIFFTX.bit.TXFIFORESET = 1;

    sci->SCIFFRX.bit.RXFIFORESET = 0;   // RX: fifo reset
    sci->SCIFFRX.bit.RXFFINTCLR = 1;    // RX: clear interrupt flag
    sci->SCIFFRX.bit.RXFFIENA = 1;      // RX: enable fifo interrupt
    sci->SCIFFRX.bit.RXFFIL = 0x1;      // RX: fifo interrupt
    sci->SCIFFRX.bit.RXFIFORESET = 1;   // RX: re-enable fifo

    sci->SCICTL2.bit.RXBKINTENA = 0;    // disable receiver/error interrupt
    sci->SCICTL2.bit.TXINTENA = 0;      // disable transmitter interrupt

    sci->SCICTL1.bit.TXWAKE = 0;
    sci->SCICTL1.bit.SLEEP = 0;         // disable sleep mode
    sci->SCICTL1.bit.RXENA = 1;         // enable SCI receiver
    sci->SCICTL1.bit.RXERRINTENA = 0;   // disable receive error interrupt
    sci->SCICTL1.bit.TXENA = 1;         // enable SCI transmitter
    sci->SCICTL1.bit.SWRESET = 1;       // re-enable SCI

    /* enable PIE interrupts */
    if (s == &SerialB) {
        PieCtrlRegs.PIEIER9.bit.INTx3 = 1;
        PieCtrlRegs.PIEIER9.bit.INTx4 = 1;
        IER |= (M_INT9);
        PieCtrlRegs.PIEACK.all = (PIEACK_GROUP9);
        GPIO_SetupPinMux(11, GPIO_MUX_CPU1, 6);
        GPIO_SetupPinOptions(11, GPIO_INPUT, GPIO_PULLUP);
        GPIO_SetupPinMux(10, GPIO_MUX_CPU1, 6);
        GPIO_SetupPinOptions(10, GPIO_OUTPUT, GPIO_PUSHPULL);

    }

    return 0;
}

void uninit_serialSCIB(serialSCIB_t *s)
{
    volatile struct SCI_REGS *sci = s->sci;

    /* disable PIE interrupts */
    if (s == &SerialB) {
        PieCtrlRegs.PIEIER9.bit.INTx3 = 0;
        PieCtrlRegs.PIEIER9.bit.INTx4 = 0;
        IER &= ~M_INT9;
    }

    sci->SCICTL1.bit.RXERRINTENA = 0;   // disable receive error interrupt
    sci->SCICTL2.bit.RXBKINTENA = 0;    // disable receiver/error interrupt
    sci->SCICTL2.bit.TXINTENA = 0;      // disable transmitter interrupt

    sci->SCICTL1.bit.RXENA = 0;         // disable SCI receiver
    sci->SCICTL1.bit.TXENA = 0;         // disable SCI transmitter
}



/***************************************************************************
 * SERIAL_SEND()
 *
 * "User level" function to send data via serial.  Return value is the
 * length of data successfully copied to the TX buffer.
 ***************************************************************************/
uint16_t serial_sendSCIB(serialSCIB_t *s, char *data, uint16_t len)
{
    uint16_t i = 0;
    if (len && s->TX.size < BUF_SIZESCIB) {
        for (i = 0; i < len; i++) {
            if (buf_writeSCIB_1(&s->TX, data[i] & 0x00FF) != 0) break;
        }
        s->sci->SCIFFTX.bit.TXFFINTCLR = 1;  // TX: clear interrupt flag
        s->sci->SCIFFTX.bit.TXFFIENA = 1;       // TX: enable fifo interrupt
    }
    return i;
}

// for SerialC
uint16_t init_serialSCIC(serialSCIC_t *s, uint32_t baud)
{
    volatile struct SCI_REGS *sci;
    uint32_t clk;

    if (s == &SerialC) {
        sci = &ScicRegs;
        s->sci = sci;
        
        init_bufferSCIC(&s->TX);
        GPIO_SetupPinMux(139, GPIO_MUX_CPU1, 0);
        GPIO_SetupPinOptions(139, GPIO_INPUT, GPIO_PULLUP);
        GPIO_SetupPinMux(56, GPIO_MUX_CPU1, 0);
        GPIO_SetupPinOptions(56, GPIO_OUTPUT, GPIO_PUSHPULL);

    } else {
        return 1;
    }

    /* init for standard baud,8N1 comm */
    sci->SCICTL1.bit.SWRESET = 0;       // init SCI state machines and opt flags
    sci->SCICCR.all = 0x0;
    sci->SCICTL1.all = 0x0;
    sci->SCICTL2.all = 0x0;
    sci->SCIPRI.all = 0x0;
    clk = LSPCLK_HZ;                    // set baud rate
    clk /= baud*8;
    clk--;
    sci->SCILBAUD.all = clk & 0xFF;
    sci->SCIHBAUD.all = (clk >> 8) & 0xFF;

    sci->SCICCR.bit.SCICHAR = 0x7;      // (8) 8 bits per character
    sci->SCICCR.bit.PARITYENA = 0;      // (N) disable party calculation
    sci->SCICCR.bit.STOPBITS = 0;       // (1) transmit 1 stop bit
    sci->SCICCR.bit.LOOPBKENA = 0;      // disable loopback test
    sci->SCICCR.bit.ADDRIDLE_MODE = 0;  // idle-line mode (non-multiprocessor SCI comm)

    sci->SCIFFCT.bit.FFTXDLY = 0;       // TX: zero-delay

    sci->SCIFFTX.bit.SCIFFENA = 1;      // enable SCI fifo enhancements
    sci->SCIFFTX.bit.TXFIFORESET = 0;
    sci->SCIFFTX.bit.TXFFIL = 0x0;// TX: fifo interrupt at all levels   ???? is this correct
    sci->SCIFFTX.bit.TXFFINTCLR = 1;  // TX: clear interrupt flag
    sci->SCIFFTX.bit.TXFFIENA = 0;      // TX: disable fifo interrupt
    sci->SCIFFTX.bit.TXFIFORESET = 1;

    sci->SCIFFRX.bit.RXFIFORESET = 0;   // RX: fifo reset
    sci->SCIFFRX.bit.RXFFINTCLR = 1;    // RX: clear interrupt flag
    sci->SCIFFRX.bit.RXFFIENA = 1;      // RX: enable fifo interrupt
    sci->SCIFFRX.bit.RXFFIL = 0x1;      // RX: fifo interrupt
    sci->SCIFFRX.bit.RXFIFORESET = 1;   // RX: re-enable fifo

    sci->SCICTL2.bit.RXBKINTENA = 0;    // disable receiver/error interrupt
    sci->SCICTL2.bit.TXINTENA = 0;      // disable transmitter interrupt

    sci->SCICTL1.bit.TXWAKE = 0;
    sci->SCICTL1.bit.SLEEP = 0;         // disable sleep mode
    sci->SCICTL1.bit.RXENA = 1;         // enable SCI receiver
    sci->SCICTL1.bit.RXERRINTENA = 0;   // disable receive error interrupt
    sci->SCICTL1.bit.TXENA = 1;         // enable SCI transmitter
    sci->SCICTL1.bit.SWRESET = 1;       // re-enable SCI

    /* enable PIE interrupts */
    if (s == &SerialC) {
        PieCtrlRegs.PIEIER8.bit.INTx5 = 1;
        PieCtrlRegs.PIEIER8.bit.INTx6 = 1;
        PieCtrlRegs.PIEACK.all = (PIEACK_GROUP8);
        IER |= (M_INT8);
        GPIO_SetupPinMux(139, GPIO_MUX_CPU1, 6);
        GPIO_SetupPinOptions(139, GPIO_INPUT, GPIO_PULLUP);
        GPIO_SetupPinMux(56, GPIO_MUX_CPU1, 6);
        GPIO_SetupPinOptions(56, GPIO_OUTPUT, GPIO_PUSHPULL);
    } 

    return 0;
}

void uninit_serialSCIC(serialSCIC_t *s)
{
    volatile struct SCI_REGS *sci = s->sci;

    /* disable PIE interrupts */
    if (s == &SerialC) {
        PieCtrlRegs.PIEIER8.bit.INTx5 = 0;
        PieCtrlRegs.PIEIER8.bit.INTx6 = 0;
        IER &= ~M_INT8;
    } 

    sci->SCICTL1.bit.RXERRINTENA = 0;   // disable receive error interrupt
    sci->SCICTL2.bit.RXBKINTENA = 0;    // disable receiver/error interrupt
    sci->SCICTL2.bit.TXINTENA = 0;      // disable transmitter interrupt

    sci->SCICTL1.bit.RXENA = 0;         // disable SCI receiver
    sci->SCICTL1.bit.TXENA = 0;         // disable SCI transmitter
}



/***************************************************************************
 * SERIAL_SEND()
 *
 * "User level" function to send data via serial.  Return value is the
 * length of data successfully copied to the TX buffer.
 ***************************************************************************/
uint16_t serial_sendSCIC(serialSCIC_t *s, char *data, uint16_t len)
{
    uint16_t i = 0;
    if (len && s->TX.size < BUF_SIZESCIC) {
        for (i = 0; i < len; i++) {
            if (buf_writeSCIC_1(&s->TX, data[i] & 0x00FF) != 0) break;
        }
        s->sci->SCIFFTX.bit.TXFFINTCLR = 1;  // TX: clear interrupt flag
        s->sci->SCIFFTX.bit.TXFFIENA = 1;       // TX: enable fifo interrupt
    }
    return i;
}

// For Serial D
uint16_t init_serialSCID(serialSCID_t *s, uint32_t baud)
{
    volatile struct SCI_REGS *sci;
    uint32_t clk;

    if (s == &SerialD) {
        sci = &ScidRegs;
        s->sci = sci;
        
        init_bufferSCID(&s->TX);
        GPIO_SetupPinMux(105, GPIO_MUX_CPU1, 0);
        GPIO_SetupPinOptions(105, GPIO_INPUT, GPIO_PULLUP);
        GPIO_SetupPinMux(104, GPIO_MUX_CPU1, 0);
        GPIO_SetupPinOptions(104, GPIO_OUTPUT, GPIO_PUSHPULL);
    }
    else {
        return 1;
    }

    /* init for standard baud,8N1 comm */
    sci->SCICTL1.bit.SWRESET = 0;       // init SCI state machines and opt flags
    sci->SCICCR.all = 0x0;
    sci->SCICTL1.all = 0x0;
    sci->SCICTL2.all = 0x0;
    sci->SCIPRI.all = 0x0;
    clk = LSPCLK_HZ;                    // set baud rate
    clk /= baud*8;
    clk--;
    sci->SCILBAUD.all = clk & 0xFF;
    sci->SCIHBAUD.all = (clk >> 8) & 0xFF;

    sci->SCICCR.bit.SCICHAR = 0x7;      // (8) 8 bits per character
    sci->SCICCR.bit.PARITYENA = 0;      // (N) disable party calculation
    sci->SCICCR.bit.STOPBITS = 0;       // (1) transmit 1 stop bit
    sci->SCICCR.bit.LOOPBKENA = 0;      // disable loopback test
    sci->SCICCR.bit.ADDRIDLE_MODE = 0;  // idle-line mode (non-multiprocessor SCI comm)

    sci->SCIFFCT.bit.FFTXDLY = 0;       // TX: zero-delay

    sci->SCIFFTX.bit.SCIFFENA = 1;      // enable SCI fifo enhancements
    sci->SCIFFTX.bit.TXFIFORESET = 0;
    sci->SCIFFTX.bit.TXFFIL = 0x0;// TX: fifo interrupt at all levels   ???? is this correct
    sci->SCIFFTX.bit.TXFFINTCLR = 1;  // TX: clear interrupt flag
    sci->SCIFFTX.bit.TXFFIENA = 0;      // TX: disable fifo interrupt
    sci->SCIFFTX.bit.TXFIFORESET = 1;

    sci->SCIFFRX.bit.RXFIFORESET = 0;   // RX: fifo reset
    sci->SCIFFRX.bit.RXFFINTCLR = 1;    // RX: clear interrupt flag
    sci->SCIFFRX.bit.RXFFIENA = 1;      // RX: enable fifo interrupt
    sci->SCIFFRX.bit.RXFFIL = 0x1;      // RX: fifo interrupt
    sci->SCIFFRX.bit.RXFIFORESET = 1;   // RX: re-enable fifo

    sci->SCICTL2.bit.RXBKINTENA = 0;    // disable receiver/error interrupt
    sci->SCICTL2.bit.TXINTENA = 0;      // disable transmitter interrupt

    sci->SCICTL1.bit.TXWAKE = 0;
    sci->SCICTL1.bit.SLEEP = 0;         // disable sleep mode
    sci->SCICTL1.bit.RXENA = 1;         // enable SCI receiver
    sci->SCICTL1.bit.RXERRINTENA = 0;   // disable receive error interrupt
    sci->SCICTL1.bit.TXENA = 1;         // enable SCI transmitter
    sci->SCICTL1.bit.SWRESET = 1;       // re-enable SCI

    /* enable PIE interrupts */
    if (s == &SerialD) {
        PieCtrlRegs.PIEIER8.bit.INTx7 = 1;
        PieCtrlRegs.PIEIER8.bit.INTx8 = 1;
        PieCtrlRegs.PIEACK.all = (PIEACK_GROUP8);
        IER |= (M_INT8);
        GPIO_SetupPinMux(105, GPIO_MUX_CPU1, 6);
        GPIO_SetupPinOptions(105, GPIO_INPUT, GPIO_PULLUP);
        GPIO_SetupPinMux(104, GPIO_MUX_CPU1, 6);
        GPIO_SetupPinOptions(104, GPIO_OUTPUT, GPIO_PUSHPULL);

    }

    return 0;
}

void uninit_serialSCID(serialSCID_t *s)
{
    volatile struct SCI_REGS *sci = s->sci;

    /* disable PIE interrupts */
    if (s == &SerialD) {
        PieCtrlRegs.PIEIER8.bit.INTx7 = 0;
        PieCtrlRegs.PIEIER8.bit.INTx8 = 0;
        IER &= ~M_INT8;
    }

    sci->SCICTL1.bit.RXERRINTENA = 0;   // disable receive error interrupt
    sci->SCICTL2.bit.RXBKINTENA = 0;    // disable receiver/error interrupt
    sci->SCICTL2.bit.TXINTENA = 0;      // disable transmitter interrupt

    sci->SCICTL1.bit.RXENA = 0;         // disable SCI receiver
    sci->SCICTL1.bit.TXENA = 0;         // disable SCI transmitter
}



/***************************************************************************
 * SERIAL_SEND()
 *
 * "User level" function to send data via serial.  Return value is the
 * length of data successfully copied to the TX buffer.
 ***************************************************************************/
uint16_t serial_sendSCID(serialSCID_t *s, char *data, uint16_t len)
{
    uint16_t i = 0;
    if (len && s->TX.size < BUF_SIZESCID) {
        for (i = 0; i < len; i++) {
            if (buf_writeSCID_1(&s->TX, data[i] & 0x00FF) != 0) break;
        }
        s->sci->SCIFFTX.bit.TXFFINTCLR = 1;  // TX: clear interrupt flag
        s->sci->SCIFFTX.bit.TXFFIENA = 1;       // TX: enable fifo interrupt
    }
    return i;
}



/***************************************************************************
 * TXxINT_DATA_SENT()
 *
 * Executed when transmission is ready for additional data.  These functions
 * read the next char of data and put it in the TXBUF register for transfer.
 ***************************************************************************/
#ifdef _FLASH
#pragma CODE_SECTION(TXAINT_data_sent, ".TI.ramfunc");
#endif
__interrupt void TXAINT_data_sent(void)
{    
    // Set interrupt priority:
    volatile Uint16 TempPIEIER = PieCtrlRegs.PIEIER9.all;
    IER |= M_INT9;
    IER    &= MINT9;                         // Set "global" priority
    PieCtrlRegs.PIEIER9.all &= MG9_2;   // Set "group"  priority
    PieCtrlRegs.PIEACK.all = 0xFFFF;   // Enable PIE interrupts
    __asm("  NOP");
    EINT;
    char data;
    if (buf_readSCIA_1(&SerialA.TX,0,&data) == 0) {
        while ( (buf_readSCIA_1(&SerialA.TX,0,&data) == 0)
                && (SerialA.sci->SCIFFTX.bit.TXFFST != 0x10) ) {
            buf_removeSCIA(&SerialA.TX, 1);
            SerialA.sci->SCITXBUF.all = data;
        }
    } else {
        SerialA.sci->SCIFFTX.bit.TXFFIENA = 0;      // TX: disable fifo interrupt
    }
    SerialA.sci->SCIFFTX.bit.TXFFINTCLR = 1;  // TX: clear interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP9;
    DINT;
    PieCtrlRegs.PIEIER9.all = TempPIEIER;
}


//for serialB
#ifdef _FLASH
#pragma CODE_SECTION(TXBINT_data_sent, ".TI.ramfunc");
#endif
__interrupt void TXBINT_data_sent(void)
{    
    // Set interrupt priority:
    volatile Uint16 TempPIEIER = PieCtrlRegs.PIEIER9.all;
    IER |= M_INT9;
    IER    &= MINT9;                         // Set "global" priority
    PieCtrlRegs.PIEIER9.all &= MG9_4;   // Set "group"  priority
    PieCtrlRegs.PIEACK.all = 0xFFFF;   // Enable PIE interrupts
    __asm("  NOP");
    EINT;
    char data;
    if (buf_readSCIB_1(&SerialB.TX,0,&data) == 0) {
        while ( (buf_readSCIB_1(&SerialB.TX,0,&data) == 0)
                && (SerialB.sci->SCIFFTX.bit.TXFFST != 0x10) ) {
            buf_removeSCIB(&SerialB.TX, 1);
            SerialB.sci->SCITXBUF.all = data;
        }
    } else {
        SerialB.sci->SCIFFTX.bit.TXFFIENA = 0;      // TX: disable fifo interrupt
    }
    SerialB.sci->SCIFFTX.bit.TXFFINTCLR = 1;  // TX: clear interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP9;
    DINT;
    PieCtrlRegs.PIEIER9.all = TempPIEIER;
}


//for serialC
#ifdef _FLASH
#pragma CODE_SECTION(TXCINT_data_sent, ".TI.ramfunc");
#endif
__interrupt void TXCINT_data_sent(void)
{
    // Set interrupt priority:
    volatile Uint16 TempPIEIER = PieCtrlRegs.PIEIER8.all;
    IER |= M_INT8;
    IER    &= MINT8;                         // Set "global" priority
    PieCtrlRegs.PIEIER8.all &= MG8_6;   // Set "group"  priority
    PieCtrlRegs.PIEACK.all = 0xFFFF;   // Enable PIE interrupts
    __asm("  NOP");
    EINT;

    char data;
    if (buf_readSCIC_1(&SerialC.TX,0,&data) == 0) {
        while ( (buf_readSCIC_1(&SerialC.TX,0,&data) == 0)
                && (SerialC.sci->SCIFFTX.bit.TXFFST != 0x10) ) {
            buf_removeSCIC(&SerialC.TX, 1);
            SerialC.sci->SCITXBUF.all = data;
        }
    } else {
        SerialC.sci->SCIFFTX.bit.TXFFIENA = 0;      // TX: disable fifo interrupt
    }
    SerialC.sci->SCIFFTX.bit.TXFFINTCLR = 1;  // TX: clear interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP8;
    DINT;
    PieCtrlRegs.PIEIER8.all = TempPIEIER;
}

//for serialD
#ifdef _FLASH
#pragma CODE_SECTION(TXDINT_data_sent, ".TI.ramfunc");
#endif
__interrupt void TXDINT_data_sent(void)
{
    // Set interrupt priority:
    volatile Uint16 TempPIEIER = PieCtrlRegs.PIEIER8.all;
    IER |= M_INT8;
    IER    &= MINT8;                         // Set "global" priority
    PieCtrlRegs.PIEIER8.all &= MG8_8;   // Set "group"  priority
    PieCtrlRegs.PIEACK.all = 0xFFFF;   // Enable PIE interrupts
    __asm("  NOP");
    EINT;
    char data;
    if (buf_readSCID_1(&SerialD.TX,0,&data) == 0) {
        while ( (buf_readSCID_1(&SerialD.TX,0,&data) == 0)
                && (SerialD.sci->SCIFFTX.bit.TXFFST != 0x10) ) {
            buf_removeSCID(&SerialD.TX, 1);
            SerialD.sci->SCITXBUF.all = data;
        }
    } else {
        SerialD.sci->SCIFFTX.bit.TXFFIENA = 0;      // TX: disable fifo interrupt
    }
    SerialD.sci->SCIFFTX.bit.TXFFINTCLR = 1;  // TX: clear interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP8;
    DINT;
    PieCtrlRegs.PIEIER8.all = TempPIEIER;
}

extern uint16_t SpiRAM_transmit_done;
uint16_t SpiRAM_matlab_state = 0; //use for getting sci command
char SpiRAM_send_info[3];         // send "*, NUM_PACKET, NUM_VAR"
extern uint16_t SpiRAM_spi_state;
extern uint32_t SpiRAM_read_packet_count; // the location to read the packet
extern uint16_t SpiRAM_spi_read_count;    // number of total spi read
extern uint16_t SpiRAM_buf_len;           // number of things in the buffer
extern uint32_t SpiRAM_time_entered;      // for assigning address for the writing with DMA

// for SerialA
#ifdef _FLASH
#pragma CODE_SECTION(RXAINT_recv_ready, ".TI.ramfunc");
#endif
__interrupt void RXAINT_recv_ready(void)
{
    // Set interrupt priority:
    volatile Uint16 TempPIEIER = PieCtrlRegs.PIEIER9.all;
    IER |= M_INT9;
    IER    &= MINT9;                          // Set "global" priority
    PieCtrlRegs.PIEIER9.all &= MG9_1;   // Set "group"  priority
    PieCtrlRegs.PIEACK.all = 0xFFFF;   // Enable PIE interrupts
    __asm("  NOP");
    EINT;
    RXAdata = SciaRegs.SCIRXBUF.all;

    /* SCI PE or FE error */
    if (RXAdata & 0xC000)
    {
        SciaRegs.SCICTL1.bit.SWRESET = 0;
        SciaRegs.SCICTL1.bit.SWRESET = 1;
        SciaRegs.SCIFFRX.bit.RXFIFORESET = 0;
        SciaRegs.SCIFFRX.bit.RXFIFORESET = 1;
    }
    else
    {
        RXAdata = RXAdata & 0x00FF;
        numRXA++;
        // New Code to come
        if (SpiRAM_transmit_done)
        {
            // wait for 0xAA
            if (SpiRAM_matlab_state == 0)
            {
                if (RXAdata == 0xAA)
                {
                    SpiRAM_matlab_state = 1;
                }
                else if (RXAdata == 0xCC)
                {
                    SpiRAM_matlab_state = 10;
                }
                else
                {
                    SpiRAM_matlab_state = 0;
                }
            }
            else if (SpiRAM_matlab_state == 1)
            {
                // wait for 0x55
                if (RXAdata == 0x55)
                {
                    // Set to GPIO19 to manually move chip select high low when not using DMA.
                    GPIO_SetupPinMux(19, GPIO_MUX_CPU1, 0);  // Set as GPIO19
                    SpiRAM_matlab_state = 2;
                    // setup spi rx interrupt for getting data from spiram
                    SpiRAM_send_info[0] = '*';
                    SpiRAM_send_info[1] = NUM_PACKET;
                    SpiRAM_send_info[2] = NUM_VAR;
                    serial_sendSCIA(&SerialA, SpiRAM_send_info, 3);
                    SpiaRegs.SPIFFRX.bit.RXFIFORESET = 0; // Write 0 to reset the FIFO pointer to zero, and hold in reset
                    SpiaRegs.SPIFFRX.bit.RXFFOVFCLR = 1;  // Write 1 to clear SPIFFRX[RXFFOVF] just in case it is set
                    SpiaRegs.SPIFFRX.bit.RXFFINTCLR = 1;  // Write 1 to clear SPIFFRX[RXFFINT] flag just in case it is set
                    SpiaRegs.SPIFFRX.bit.RXFFIENA = 1;    // Enable the RX FIFO Interrupt.  RXFFST >= RXFFIL
                    SpiaRegs.SPIFFRX.bit.RXFIFORESET = 1; // Re-enable receive FIFO operation
                    SpiaRegs.SPIFFRX.bit.RXFFIL = 1;
                    SpiRAM_spi_state = 1;
                    GpioDataRegs.GPACLEAR.bit.GPIO19 = 1;   // slave select low
                    SpiaRegs.SPITXBUF = 0x0540;             // write0x01 sequential mode(100 0000)
                }
                else
                {
                    SpiRAM_matlab_state = 0;
                }
            }
            else if (SpiRAM_matlab_state == 2)
            {
                if (RXAdata == 0xDD)
                {
                    // Set to GPIO19 to manually move chip select high low when not using DMA.
                    GPIO_SetupPinMux(19, GPIO_MUX_CPU1, 0);  // Set as GPIO19
                    SpiRAM_spi_state = 1;

                    SpiaRegs.SPIFFRX.bit.RXFIFORESET = 0;   // Write 0 to reset the FIFO pointer to zero, and hold in reset
                    SpiaRegs.SPIFFRX.bit.RXFFOVFCLR = 1;    // Write 1 to clear SPIFFRX[RXFFOVF] just in case it is set
                    SpiaRegs.SPIFFRX.bit.RXFFINTCLR = 1;    // Write 1 to clear SPIFFRX[RXFFINT] flag just in case it is set
                    SpiaRegs.SPIFFRX.bit.RXFFIENA = 1;      // Enable the RX FIFO Interrupt.  RXFFST >= RXFFIL
                    SpiaRegs.SPIFFRX.bit.RXFIFORESET = 1;   // Re-enable receive FIFO operation
                    GpioDataRegs.GPACLEAR.bit.GPIO19 = 1;   // slave select low
                    SpiaRegs.SPITXBUF = 0x0540;             // write0x01 sequential mode(100 0000)

                    SpiRAM_read_packet_count += 1;
                    SpiRAM_spi_read_count = 0;
                    if (SpiRAM_read_packet_count == NUM_PACKET * NUM_VAR)
                    {
                        SpiRAM_read_packet_count = 0; // reset packet read location when done reading everything
                    }
                }
                else if (RXAdata == 0xBB)
                {
                    SpiRAM_matlab_state = 0;
                    SpiRAM_spi_state = 0;
                    SpiRAM_spi_read_count = 0;
                    SpiaRegs.SPIFFRX.bit.RXFFIL = 2;
                }
            }
            else if (SpiRAM_matlab_state == 10)
            { // get data command
                SpiRAM_matlab_state = 0;
                if (RXAdata == 0x55)
                {
                    SpiRAM_transmit_done = 0; // start transmitting
                    GpioDataRegs.GPFCLEAR.bit.GPIO160 = 1;  // Turn off status LED for SPIRAM transfer
                    SpiRAM_spi_state = 0;
                    SpiRAM_spi_read_count = 0;
                    SpiRAM_buf_len = 0;
                    SpiRAM_time_entered = 0;
                    SpiRAM_read_packet_count = 0; // reset packet read for next new packet
                }
            }
        }
    }

    SciaRegs.SCIFFRX.bit.RXFFINTCLR = 1;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP9;
    DINT;
    PieCtrlRegs.PIEIER9.all = TempPIEIER;

}

//for SerialB
#ifdef _FLASH
#pragma CODE_SECTION(RXBINT_recv_ready, ".TI.ramfunc");
#endif
__interrupt void RXBINT_recv_ready(void)
{
    // Set interrupt priority:
    volatile Uint16 TempPIEIER = PieCtrlRegs.PIEIER9.all;
    IER |= M_INT9;
    IER    &= MINT9;                         // Set "global" priority
    PieCtrlRegs.PIEIER9.all &= MG9_3;   // Set "group"  priority
    PieCtrlRegs.PIEACK.all = 0xFFFF;   // Enable PIE interrupts
    __asm("  NOP");
    EINT;    
    RXBdata = ScibRegs.SCIRXBUF.all;

    /* SCI PE or FE error */
    if (RXBdata & 0xC000) {
        ScibRegs.SCICTL1.bit.SWRESET = 0;
        ScibRegs.SCICTL1.bit.SWRESET = 1;
        ScibRegs.SCIFFRX.bit.RXFIFORESET = 0;
        ScibRegs.SCIFFRX.bit.RXFIFORESET = 1;
    } else {
        RXBdata = RXBdata & 0x00FF;
        if (COMB_state == 0) {

            if (RXBdata == '*') {
                COMB_state = 1; 
            } else {
                COMB_state = 0;
            }
        } else if (COMB_state == 1) {

            if (RXBdata == '*') {
                COMB_state = 10; // into the read mode
                received_CAM_countThreshold1 = 0;
            } else if (RXBdata == '!') {
                COMB_state = 20; // into the read mode
                received_CAM_countThreshold2 = 0;
            } else {
                COMB_state = 0;
            }
        } else if (COMB_state == 10) {

            if ((received_CAM_countThreshold1 % 2) == 0) {
                COMBLSB = RXBdata;
            } else {
                DataFromCameraThreshold1.rawData[received_CAM_countThreshold1/2] = (RXBdata << 8) | COMBLSB;
            }
            received_CAM_countThreshold1++;
            if (received_CAM_countThreshold1 >= 4*CAMNUM_FROM_FLOATS) {
                received_CAM_countThreshold1 = 0;
                COMB_state = 0;
                fromCAMvaluesThreshold1[0] = DataFromCameraThreshold1.floatData[0];
                fromCAMvaluesThreshold1[1] = DataFromCameraThreshold1.floatData[1];
                fromCAMvaluesThreshold1[2] = DataFromCameraThreshold1.floatData[2];
                fromCAMvaluesThreshold1[3] = DataFromCameraThreshold1.floatData[3];
                fromCAMvaluesThreshold1[4] = DataFromCameraThreshold1.floatData[4];
                fromCAMvaluesThreshold1[5] = DataFromCameraThreshold1.floatData[5];
                fromCAMvaluesThreshold1[6] = DataFromCameraThreshold1.floatData[6];
                fromCAMvaluesThreshold1[7] = DataFromCameraThreshold1.floatData[7];
                fromCAMvaluesThreshold1[8] = DataFromCameraThreshold1.floatData[8];
                NewCAMDataThreshold1 = 1;  // Flag new data
            }
        } else if (COMB_state == 20) {
            if ((received_CAM_countThreshold2 % 2) == 0) {
                COMBLSB = RXBdata;
            } else {
                DataFromCameraThreshold2.rawData[received_CAM_countThreshold2/2] = (RXBdata << 8) | COMBLSB;
            }
            received_CAM_countThreshold2++;
            if (received_CAM_countThreshold2 >= 4*CAMNUM_FROM_FLOATS) {
                received_CAM_countThreshold2 = 0;
                COMB_state = 0;
                fromCAMvaluesThreshold2[0] = DataFromCameraThreshold2.floatData[0];
                fromCAMvaluesThreshold2[1] = DataFromCameraThreshold2.floatData[1];
                fromCAMvaluesThreshold2[2] = DataFromCameraThreshold2.floatData[2];
                fromCAMvaluesThreshold2[3] = DataFromCameraThreshold2.floatData[3];
                fromCAMvaluesThreshold2[4] = DataFromCameraThreshold2.floatData[4];
                fromCAMvaluesThreshold2[5] = DataFromCameraThreshold2.floatData[5];
                fromCAMvaluesThreshold2[6] = DataFromCameraThreshold2.floatData[6];
                fromCAMvaluesThreshold2[7] = DataFromCameraThreshold2.floatData[7];
                fromCAMvaluesThreshold2[8] = DataFromCameraThreshold2.floatData[8];
                NewCAMDataThreshold2 = 1;  // Flag new data
            }
        } else {
            COMB_state = 0;
        }

        numRXB ++;
    }

    ScibRegs.SCIFFRX.bit.RXFFINTCLR = 1;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP9;
    DINT;
    PieCtrlRegs.PIEIER9.all = TempPIEIER;
}


// for SerialC
#ifdef _FLASH
#pragma CODE_SECTION(RXCINT_recv_ready, ".TI.ramfunc");
#endif
__interrupt void RXCINT_recv_ready(void)
{
    // Set interrupt priority:
    volatile Uint16 TempPIEIER = PieCtrlRegs.PIEIER8.all;
    IER |= M_INT8;
    IER    &= MINT8;                         // Set "global" priority
    PieCtrlRegs.PIEIER8.all &= MG8_5;   // Set "group"  priority
    PieCtrlRegs.PIEACK.all = 0xFFFF;   // Enable PIE interrupts
    __asm("  NOP");
    EINT;
    
    RXCdata = ScicRegs.SCIRXBUF.all;

    /* SCI PE or FE error */
    if (RXCdata & 0xC000) {
        ScicRegs.SCICTL1.bit.SWRESET = 0;
        ScicRegs.SCICTL1.bit.SWRESET = 1;
        ScicRegs.SCIFFRX.bit.RXFIFORESET = 0;
        ScicRegs.SCIFFRX.bit.RXFIFORESET = 1;
    } else {
        RXCdata = RXCdata & 0x00FF;
		if (ESP8266insidecommands == 1) {
			if (ESP8266whichcommand == 1) {
				past4[0] = RXCdata;
				if ((past4[0]=='\n') && (past4[1]=='\r') && (past4[2]=='K') && (past4[3]=='O')) {

					ESP8266whichcommand = 2;
					displayLEDletter(1);
					serial_sendSCIC(&SerialC,"AT+CWMODE=3\r\n",strlen("AT+CWMODE=3\r\n"));
					past4[0] = '\0';
					past4[1] = '\0';
					past4[2] = '\0';
					past4[3] = '\0';
				}
				past4[3] = past4[2];
				past4[2] = past4[1];
				past4[1] = past4[0];
			} else if (ESP8266whichcommand == 2) {
				past4[0] = RXCdata;
				if ((past4[0]=='\n') && (past4[1]=='\r') && (past4[2]=='K') && (past4[3]=='O')) {

					ESP8266whichcommand = 3;
					displayLEDletter(2);
					
					serial_sendSCIC(&SerialC,"AT+CWJAP=\"COECSLNIGHT\",\"f33dback5\"\r\n",strlen("AT+CWJAP=\"COECSLNIGHT\",\"f33dback5\"\r\n"));
					past4[0] = '\0';
					past4[1] = '\0';
					past4[2] = '\0';
					past4[3] = '\0';
				}
				past4[3] = past4[2];
				past4[2] = past4[1];
				past4[1] = past4[0];
			} else if (ESP8266whichcommand == 3) {
				past4[0] = RXCdata;
				if ((past4[0]=='\n') && (past4[1]=='\r') && (past4[2]=='K') && (past4[3]=='O')) {

					displayLEDletter(3);
					ESP8266whichcommand = 4;
					serial_sendSCIC(&SerialC, "AT+CIPSTA=\"192.168.1.58\"\r\n", strlen("AT+CIPSTA=\"192.168.1.58\"\r\n")); //IP address to type into labview
					past4[0] = '\0';
					past4[1] = '\0';
					past4[2] = '\0';
					past4[3] = '\0';
				}
				past4[3] = past4[2];
				past4[2] = past4[1];
				past4[1] = past4[0];
			} else if (ESP8266whichcommand == 4) {
				past4[0] = RXCdata;
				if ((past4[0]=='\n') && (past4[1]=='\r') && (past4[2]=='K') && (past4[3]=='O')) {

					displayLEDletter(4);
					ESP8266whichcommand = 5;
					serial_sendSCIC(&SerialC,"AT+CIPMUX=1\r\n", strlen("AT+CIPMUX=1\r\n"));
					past4[0] = '\0';
					past4[1] = '\0';
					past4[2] = '\0';
					past4[3] = '\0';
				}
				past4[3] = past4[2];
				past4[2] = past4[1];
				past4[1] = past4[0];
			} else if (ESP8266whichcommand == 5) {
				past4[0] = RXCdata;
				if ((past4[0]=='\n') && (past4[1]=='\r') && (past4[2]=='K') && (past4[3]=='O')) {

					ESP8266whichcommand = 6;
					displayLEDletter(5);
					serial_sendSCIC(&SerialC,"AT+CIPSERVER=1,1336\r\n", strlen("AT+CIPSERVER=1,1336\r\n")); //1336 is the port to  type into Labview
					past4[0] = '\0';
					past4[1] = '\0';
					past4[2] = '\0';
					past4[3] = '\0';
				}
				past4[3] = past4[2];
				past4[2] = past4[1];
				past4[1] = past4[0];
			} else if (ESP8266whichcommand == 6) {
				past4[0] = RXCdata;
				if ((past4[0]=='\n') && (past4[1]=='\r') && (past4[2]=='K') && (past4[3]=='O')) {

					displayLEDletter(6);
					ESP8266whichcommand = 12;  // should never get in 12
					ESP8266insidecommands = 0;
					past4[0] = '\0';
					past4[1] = '\0';
					past4[2] = '\0';
					past4[3] = '\0';
				}
				past4[3] = past4[2];
				past4[2] = past4[1];
				past4[1] = past4[0];

			} else if (ESP8266whichcommand == 12) {
				sendback[0] = ' ';
				sendback[1] = 'D';
				sendback[2] = 'a';
				sendback[3] = 'n';
				displayLEDletter(0xF);
				serial_sendSCIA(&SerialA,sendback,4);
			}

			sendback[0] = RXCdata;
			serial_sendSCIA(&SerialA,sendback,1);
		} else {  // ESP8266insidecommands == 0
			// for now just echo char
			if (sendingto8266 == 1) {
				if (RXCdata == '>') {
					serial_sendSCIC(&SerialC,sendto8266,sendtoSize);
					sendingto8266 = 0;
				}
			} else if (collect==0){
				if (RXCdata == '*'){ //Reading from teraterm, looking for * symbol to start collecting into gusarray, maybe have  different symbols for different notes?
					collect = 1;
					g = 0;
				}
			} else if (collect==1){ //If collect == 1, this is what we want to mainly edit
				if (RXCdata =='a') {
					sendingto8266 = 1;
					// Dan Block change when using 8266
					//sendtoSize = sprintf(sendto8266,"%.5f\r\n",turn);
					float dantmp = 0.0;
					sendtoSize = sprintf(sendto8266,"%.5f\r\n",dantmp);
					if (sendtoSize <= 9) {
						send8266CommandSize = strlen("AT+CIPSEND=0,0\r\n");  // second zero is place holder for a number 1 to 9
					} else {
						if (sendtoSize > 99) {
							sendtoSize = 99;
							sendto8266[97] = '\r';
							sendto8266[98] = '\n';
						}
						send8266CommandSize = strlen("AT+CIPSEND=0,00\r\n"); // second zero zero is place holder for a number 10 to 99
					}
					sprintf(send8266Command,"AT+CIPSEND=0,%d\r\n",sendtoSize);
					serial_sendSCIC(&SerialC,send8266Command,send8266CommandSize); //AT+CIPSEND is send command on chip. 0,3: Not sure what 0 is for (id?) but the 3 corresponds to length being sent.

					collect = 0;
					g=0;
				} else if (RXCdata =='\n'){ //End of array, should collect 1 or 2 floats from the * statement and turn it into myfloat variables, depending on labview
					gusarray[g]='\0';
					//sscanf(gusarray,"%f %f",&myfloat1,&myfloat2);
					sscanf(gusarray,"%f",&myfloat1);

					//turn = myfloat1;
					//UARTPrint = 1;

					collect = 0;
					g=0;
				} else {
					gusarray[g]=RXCdata;
					g++;
					if (g>=50){
						g = 0;
					}
				}
			}
			if (debugi < 100) {
				debug_array[debugi] = RXCdata;
				debugi++;
			}
			sendback[0] = RXCdata;
			serial_sendSCIA(&SerialA,sendback,1);
		}
        numRXC ++;

    }
	

    ScicRegs.SCIFFRX.bit.RXFFINTCLR = 1;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP8;
    DINT;
    PieCtrlRegs.PIEIER8.all = TempPIEIER;
}



//for SerialD
#ifdef _FLASH
#pragma CODE_SECTION(RXDINT_recv_ready, ".TI.ramfunc");
#endif
__interrupt void RXDINT_recv_ready(void)
{
    // Set interrupt priority:
    volatile Uint16 TempPIEIER = PieCtrlRegs.PIEIER8.all;
    IER |= M_INT8;
    IER    &= MINT8;                         // Set "global" priority
    PieCtrlRegs.PIEIER8.all &= MG8_7;   // Set "group"  priority
    PieCtrlRegs.PIEACK.all = 0xFFFF;   // Enable PIE interrupts
    __asm("  NOP");
    EINT;
    uint16_t i = 0;//for loop
    RXDdata = ScidRegs.SCIRXBUF.all;

    /* SCI PE or FE error */
    if (RXDdata & 0xC000) {
        ScidRegs.SCICTL1.bit.SWRESET = 0;
        ScidRegs.SCICTL1.bit.SWRESET = 1;
        ScidRegs.SCIFFRX.bit.RXFIFORESET = 0;
        ScidRegs.SCIFFRX.bit.RXFIFORESET = 1;
    } else {
        RXDdata = RXDdata & 0x00FF;
        if (com_state == 0) {
            if (RXDdata == '*') {
                com_state = 1; //for receiving path
            } else if (RXDdata == 'O') {
                com_state = 2; //for receiving optitrack data
            } else {
                com_state = 0;
            }
        } else if (com_state == 1) {
            if (RXDdata == '*') {
                com_state = 10; // into the read mode
                received_path_count = 0;
                newAstarPath = 0;
            } else if (RXDdata == '$') {
                com_state = 30;
                received_PY_count = 0;
            } else if (RXDdata == '!') {
                com_state = 40;
                received_CMD_count = 0;
            } else {
                com_state = 0;
            }
        } else if (com_state == 10) {  // this should not occurred left it here for future code with A* path planning
            path_received[received_path_count] = RXDdata;
            received_path_count++;
            if (received_path_count >= 81) {
                received_path_count = 0;
                com_state = 0;
                newAstarPath = 1;
            }
        } else if (com_state == 2) {
            if (RXDdata == 'p'){
                com_state = 20;
            } else {
                com_state = 0;
            }
        } else if (com_state == 20) {
            if (RXDdata == 't'){
                com_state = 21;
            } else {
                com_state = 0;
            }
        } else if (com_state == 21) {
            if (RXDdata == 'i'){
                com_state = 22;
            } else {
                com_state = 0;
            }
        } else if (com_state == 22) {
            if (RXDdata == ':'){
                com_state = 23;
                //                received_opti_count = 0;
            } else {
                com_state = 0;
            }
        } else if (com_state == 23) {
            if (received_opti_count % 2 == 0){  // this is for motion tracking system  left for future code
                tempLSB = RXDdata;
            } else {
                optirx.rawData[received_opti_count/2] = (RXDdata << 8)|tempLSB;
            }
            received_opti_count++;
            if (received_opti_count >= OPTITRACKDATASIZE*4) {
                if (new_optitrack == 0) {
                    for (i=0;i<OPTITRACKDATASIZE;i++) {  // x, y, heading, trackableID, framecount
                        Optitrackdata[i] = optirx.floatData[i];
                    }
                    new_optitrack = 1;
                }
                received_opti_count = 0;
                com_state = 0;
            }
        } else if (com_state == 30) {
            if ((received_PY_count % 2) == 0) {
                tempLSB = RXDdata;
            } else {
                DataFromPython.rawData[received_PY_count/2] = (RXDdata << 8)|tempLSB;
            }
            received_PY_count++;
            if (received_PY_count >= 4*PYNUM_TOFROM_FLOATS) {
                received_PY_count = 0;
                com_state = 0;
                fromPYvalues[0] = DataFromPython.floatData[0];
                fromPYvalues[1] = DataFromPython.floatData[1];
                fromPYvalues[2] = DataFromPython.floatData[2];
                fromPYvalues[3] = DataFromPython.floatData[3];
                fromPYvalues[4] = DataFromPython.floatData[4];
                fromPYvalues[5] = DataFromPython.floatData[5];
                fromPYvalues[6] = DataFromPython.floatData[6];
                fromPYvalues[7] = DataFromPython.floatData[7];
                NewPYData = 1;  // Flag new data
            }
        } else if (com_state == 40) {
            if ((received_CMD_count % 2) == 0) {
                tempLSB = RXDdata;
            } else {
                DataFromLinuxCMD.rawData[received_CMD_count/2] = (RXDdata << 8)|tempLSB;
            }
            received_CMD_count++;
            if (received_CMD_count >= 4*CMDNUM_FROM_FLOATS) {
                received_CMD_count = 0;
                com_state = 0;

                LinuxCommands[0] = DataFromLinuxCMD.floatData[0];
                LinuxCommands[1] = DataFromLinuxCMD.floatData[1];
                LinuxCommands[2] = DataFromLinuxCMD.floatData[2];
                LinuxCommands[3] = DataFromLinuxCMD.floatData[3];
                LinuxCommands[4] = DataFromLinuxCMD.floatData[4];
                LinuxCommands[5] = DataFromLinuxCMD.floatData[5];
                LinuxCommands[6] = DataFromLinuxCMD.floatData[6];
                LinuxCommands[7] = DataFromLinuxCMD.floatData[7];
                LinuxCommands[8] = DataFromLinuxCMD.floatData[8];
                LinuxCommands[9] = DataFromLinuxCMD.floatData[9];
                LinuxCommands[10] = DataFromLinuxCMD.floatData[10];
                newLinuxCommands = 1;  // Flag new data

            }
        } else {
            com_state = 0;
        }
    }
    numRXD ++;
    ScidRegs.SCIFFRX.bit.RXFFINTCLR = 1;
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP8;
    DINT;
    PieCtrlRegs.PIEIER8.all = TempPIEIER;
}


// SerialA only setup for Tera Term connection
char serial_printf_bufSCIA[BUF_SIZESCIA];

uint16_t serial_printf(serialSCIA_t *s, char *fmt, ...)
{
    va_list ap;

    va_start(ap,fmt);
    vsprintf(serial_printf_bufSCIA,fmt,ap);
    va_end(ap);

    return serial_sendSCIA(s,serial_printf_bufSCIA,strlen(serial_printf_bufSCIA));
}



