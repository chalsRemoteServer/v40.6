/*
 * IOcomms.c
 *
 *  Created on: Mar 9, 2017
 *      Author: chals
 */
/*
 * IOcomms.c
 *
 *  Created on: Dec 5, 2016
 *      Author: chals
 *      
 *      
 *      PARIDAD DE COMUNICACION RS232 DE LA PROCESADORA A LA IO 
 *       ES DE  "EVEN" POR HARDWARE
 *       
 *       UART0 es para comunicarse con la tarjeta IO
 *       
 */



#include "IOcomms.h"
#include "PE_Types.h"
#include "IOUPserial.h"
#include "errorController.h"
#include "VFDmenu.h"
#include "I2C_.h"
#include "system.h"
#include "CTS_UART0.h"
#include "RTS_UART0.h"
#include "TI2.h"
#include "maths.h"
#include "queue.h"
#include "string.h"
#include "VFDserial.h"
#include "delay.h"
#include "DSP.h"
#include "LED_DRIVER.h"

//#include "millis.h"


//definiciones
//#define  SIZEIOBUFFRX   10
//#define  SIZEIOBUFFTX   10  //NO HACER MAYOR A 250 TAMAÃ‘O HABRIA PROBLEMAS EN CODIGO uchar using compare del buffer de transmision

#define PERIODO_MS   50
volatile unsigned long Tick1ms;   // se incrementa cada 1 ms en tu timer

//variables globales internas
unsigned char *prx,*lastrx;
unsigned char RXdata[2];
extern unsigned  char buffer1[SIZE_BUFFER_TX];//del la transmision FIFO serial IOUP

//VARIABLES LIBRERIA PROCESADORA-IO
// version  1.0.3
//unsigned char isGotisEnable;//Software de recepcion de datos en la DeskTop
//unsigned char Requerimiento_en_Proceso;
//unsigned char EnableComunicationsTX;
unsigned char rxEnableFlag_IRQ;//hablita interrupcion de recepcion
//struct COMMUNICACION IO_TX;
extern unsigned char *popTX;//head y last de los array A y B
extern struct _Comando_DDS dds;
extern unsigned short int sizeof1(unsigned char *p,unsigned short int size);
extern struct _Error323_ e;//error controller data struct
extern struct _COMMs_ com;
extern struct _Signal_ Signal;

//FIN DE VARIABLES PROCESADORA -IO

typedef union{
	signed short int sigshortint;
	unsigned char byte[2];
}SigShortInt;


//estructuras
//struct TX_BUFFER txbuff[SIZEIOBUFFTX]; //arreglo de estructuras para hacer la lista doblemente ligada 
//struct Tx_Control txCon; //control de transmision
//struct Rx_Control rxCon;//control de recepcion
//struct RX_BUFFER rxbuff[SIZEIOBUFFRX];
struct COMMs_IOUP *iuComms;
struct COMMs_IOUP FIFO_IUComms[SIZE_FIFO_IOUP];
//struct SALIDAS_UP  IOouts;
struct ENTRADAS_UP IOins;
extern struct _SERIAL_ serial;//extern struct _Vector_ serial;
struct _Error323_ sysMon;
static void vTask1_Transmision_al_CPU_TFT(void);
static void vTask3_ImAlive_Transm_al_CPU_TFT(void);
static void vTask2_ADC_to_FIFO_tx_CPU_TFT(void);
static void vTask10_Comando_Deteccion_Prod(void);
static void vTask16_ErrorBAlance_Transm_al_CPU_TFT(void);
static void vTask17_Error_Offset_Unset_Transm_al_CPU_TFT(void);
static void vTask18_Error_Driver_OFF_Transm_al_CPU_TFT(void);

void init_IOcomms(void){
//unsigned char i;
	      IOUPserial_TurnRxOff();//EnableComunicationsTX=FALSE;
		  rxEnableFlag_IRQ=FALSE;
		  serial.IO.Salidas.bitA.Gotis=FALSE;
		  //rxCon.paquete=RX_FREE;
		  //RTS_UART0_PutVal(TRUE);
		  RTS_UART0_ClrVal();//NO ready to send
		  //RTS_UART0_PutVal(FALSE);//al iniciarse debe estar apagado el RTS
		  init_FIFO_comms_IOUP(); //init fifo de communication con la board uproc
		  SemaforoTX(TRUE,'w');
		  //IOouts.state=BYTE_COMMAND;
		  //IOouts.ANS_DATOS=NONE;
//		  IO_TX.Flags.ByteFlags=0;//limpiamos bandera para transmitir
//		  IO_TX.Libres=SIZE_IO_TX_BUFFER;//nodos libres en la fifo
//		  IO_TX.Flags.bitFlag.freeTXx2=TRUE; //esta libre la transmision, HASTA QUE HAYAA UN PAQUETE
//          serial.appendDDS=push_FIFO_CMD_DDS;
/*          serial.popDDS=pop_FIFO_CMD_DDS;*/
          serial.tx.appendByte=FIFO_general_1byte_push;// push_FIFO_TRANSMISION_serial_IO;//agregar byte al buffer  de tx
          serial.tx.vaciarbuff=vaciarBuffer;
          serial.vars.Flags.bitF.FreeBuffTX=TRUE;
          dds.remove=pop_FIFO_CMD_DDS;//apuntando a la funcion
          dds.append=push_FIFO_CMD_DDS;//apuntando a la funcion
          //serial.tx.resetFIFO=reset_FIFO_ser
}//fin init IO communications



/*Driver principal de transmision al display * por serial* */
static void vTask1_Transmision_al_CPU_TFT(void){
static unsigned char estado;
static uint8_t dato;
unsigned char *x;
	x=&dato;
    switch(estado){
    	case 1:if(com.TxDisp.ncount>0){estado++;}break;
    	case 2:if(com.TxDisp.dequeue(x,&com.TxDisp)){estado++;}break;
    	case 3:if(VFDserial_SendChar(*x)==0){estado++;}break;
    	//case 4:if(VFDserial_GetTxComplete())estado++;break;//buffer tx vacio?
       	default:estado=1;break;}//fin de estado
}//fin de transmision del display tft-----------------------------------



//STX,CMD,LEN,ETX Manda comando, que dice que estamos conectados
static void vTask3_ImAlive_Transm_al_CPU_TFT(void){
static unsigned char estado72;
//const unsigned char cmd=CMD_IM_ALIVE;
const unsigned char len=0xFF,SIZE_TRAMA=4;
//const unsigned long int TIME_MONITOR=160000;
static unsigned char  datos[SIZE_TRAMA],i;
//static unsigned int count;
static dlong delay,pasado;
dlong ahora; 
const word TIME_SEND=2500;//miliseconds, tiempo, lapso para transmitir comando ImAlive
		
    switch(estado72){
		case 1:delay=0;estado72++;break;
    	case 2:ahora=millis();
    		   delay+=ahora-pasado;
    	       if(delay>TIME_SEND){pasado=0;
    	    	         estado72++;}
    	       pasado=ahora;break;
    	case 4:datos[0]=STX;datos[1]=cmd;datos[2]=len;estado72++;break;
    	case 5:datos[3]=ETX;i=0;estado72++;
			   LED_DRIVER_NegVal(); 	
		       break;
    	case 3:if(solicitarRecurso(ID_vTask_3))estado72++;break;
    	case 6:if(com.TxDisp.append(datos[i],&com.TxDisp))estado72++;break;
    	case 7:if(++i<SIZE_TRAMA)estado72--;
    	       else{estado72++;}break;
		case 8://Monitor_System_Diagnostico_LEDs(CMD_IM_ALIVE);
		       estado72++;break;
		case 9:if(liberarRecurso(ID_vTask_3))estado72++;break;
		default:estado72=1;break;}//fin switch------------
}//fin de transmision del display tft------------------------------------


static void vTask16_ErrorBAlance_Transm_al_CPU_TFT(void){
static unsigned char estado16;
const unsigned char cmd=CMD_ERR_BAL;
const unsigned char len=0xFF,SIZE_TRAMA=4;
static unsigned char  datos[SIZE_TRAMA],i;
static dlong delay,pasado;
dlong ahora; 
const word TIME_SEND=6500;//miliseconds, tiempo, lapso para transmitir comando ImAlive
		
  
	  switch(estado16){
		case 1:if(sys.u.bits.error_Bal){
			        delay=0;estado16++;}
		       break;
		case 2:ahora=millis();
			   delay+=ahora-pasado;
			   if(delay>TIME_SEND){pasado=0;
						 estado16++;}
			   pasado=ahora;break;
		case 3:if(solicitarRecurso(ID_vTask_16))estado16++;break;
		case 4:datos[0]=STX;datos[1]=cmd;datos[2]=len;estado16++;break;
		case 5:datos[3]=ETX;i=0;estado16++;break;
		case 6:if(com.TxDisp.append(datos[i],&com.TxDisp))estado16++;break;
		case 7:if(++i<SIZE_TRAMA)estado16--;
			   else{estado16++;}break;
		case 8://Monitor_System_Diagnostico_LEDs(CMD_IM_ALIVE);
			   estado16++;break;
		case 9:if(liberarRecurso(ID_vTask_16))estado16++;break;
		default:estado16=1;break;}//fin switch------------
}//fin vTask16_ErrorBAlance_Transm_al_CPU_TFT---------------


static void vTask17_Error_Offset_Unset_Transm_al_CPU_TFT(void){
static unsigned char estado17;
const unsigned char cmd=CMD_ERR_OFFS_UNSET;
const unsigned char len=0xFF,SIZE_TRAMA=4;
static unsigned char  datos[SIZE_TRAMA],i;
static dlong delay,pasado;
dlong ahora; 
const word TIME_SEND=6500;//miliseconds, tiempo, lapso para transmitir comando ImAlive
		
  
	  switch(estado17){
		case 1:if(sys.u.bits.error_offset_unset){
			        delay=0;estado17++;}
		       break;
		case 2:ahora=millis();
			   delay+=ahora-pasado;
			   if(delay>TIME_SEND){pasado=0;
						 estado17++;}
			   pasado=ahora;break;
		case 3:if(solicitarRecurso(ID_vTask_17))estado17++;break;
		case 4:datos[0]=STX;datos[1]=cmd;datos[2]=len;estado17++;break;
		case 5:datos[3]=ETX;i=0;estado17++;break;
		case 6:if(com.TxDisp.append(datos[i],&com.TxDisp))estado17++;break;
		case 7:if(++i<SIZE_TRAMA)estado17--;
			   else{estado17++;}break;
		case 8://Monitor_System_Diagnostico_LEDs(CMD_IM_ALIVE);
		       estado17++;break;
		case 9:if(liberarRecurso(ID_vTask_17))estado17++;break;
		default:estado17=1;break;}//fin switch------------
}//fin vTask17_Error_Offset_Unset_Transm_al_CPU_TFT-------


static void vTask18_Error_Driver_OFF_Transm_al_CPU_TFT(void){
static unsigned char estado18;
const unsigned char cmd=CMD_ERR_DRIVER_OFF;
const unsigned char len=0xFF,SIZE_TRAMA=4;
static unsigned char  datos[SIZE_TRAMA],i;
static dlong delay,pasado;
dlong ahora; 
const word TIME_SEND=6500;//miliseconds, tiempo, lapso para transmitir comando ImAlive
		
  
	  switch(estado18){
		case 1:if(sys.u.bits.error_Driver_Signal){
			        delay=0;estado18++;}
		       break;
		case 2:ahora=millis();
			   delay+=ahora-pasado;
			   if(delay>TIME_SEND){pasado=0;
						 estado18++;}
			   pasado=ahora;break;
		case 3:if(solicitarRecurso(ID_vTask_18))estado18++;break;
		case 4:datos[0]=STX;datos[1]=cmd;datos[2]=len;estado18++;break;
		case 5:datos[3]=ETX;i=0;estado18++;break;
		case 6:if(com.TxDisp.append(datos[i],&com.TxDisp))estado18++;break;
		case 7:if(++i<SIZE_TRAMA)estado18--;
			   else{estado18++;}break;
		case 8://Monitor_System_Diagnostico_LEDs(CMD_IM_ALIVE);
		       estado18++;break;
		case 9:if(liberarRecurso(ID_vTask_18))estado18++;break;
		default:estado18=1;break;}//fin switch------------
}//fin vTask18_Error_Driver_OFF_Transm_al_CPU_TFT-------



        // STX,CMD,LEN,XH,XL,YH,YL,CRC,ETX
static unsigned char calculaCRC(const unsigned char *data, unsigned char len) {
enum {CRC_POLY=0x07};
unsigned char crc = 0x00;                                       // valor inicial del CRC
unsigned char i, j;                                             // contadores de bytes y bits

for (i = 0; i < len; i++) { crc ^= data[i];                    // XOR con el byte actual
        for (j = 0; j < 8; j++) {                               // procesar cada bit
            if (crc & 0x80) { crc = (crc << 1) ^ CRC_POLY; }    // bit MSB=1, desplazar y XOR
            else { crc <<= 1; }}}                                 // bit MSB=0, solo desplaza}
return crc;                                                     // devolver CRC calculado
} // fin calculaCRC8 ------------------------------------------ posicion 66



/* los datos crudos del ADC se meten ala fifo TX SERIAL
 * ya con el protocolo 
 * STX,CMD,LEN,dato1H,dato1L,dato2H,datos2L,CRC,ETX * */
static void vTask2_ADC_to_FIFO_tx_CPU_TFT(void){
static unsigned char estado,tramas;
//static unsigned long tPrev;
static signed short int x,y;
static signed short j;
static unsigned char i,k,n;   //LEN=Bytes de datos
const unsigned char cmd=CMD_DDS,len=4;
static dlong tPrev  = 0,now;

enum{ N_PUNTOS  = 4,
	  LEN_DATOS = N_PUNTOS*4,        // 4 puntos * (XH,XL,YH,YL) = 16 bytes
	  LEN       = LEN_DATOS+1,       // datos + CRC (igual que antes: 4+1=5)
	  SIZE_TRAMA= LEN_DATOS+5 };     // STX,CMD,LEN + datos + CRC + ETX = 21
enum{ SIZE_DATA=2000 };
static unsigned char datos[SIZE_TRAMA];

static const signed short int dataX[SIZE_DATA]={15,40,64,65,82,13,28,76,79,71,53,100,
                                         73,70,93,99,98,62,96,98,75,56,30,0,
                                         78,10,14,36,12,57,1,87,62,86,40,26,
                                         50,32,44,45,48,95,65,81,9,92,43,11,
                                         71,68,37,36,58,18,82,90,91,73,39,3,
                                         90,47,46,59,54,11,51,74,70,63,14,54,
                                         64,96,76,62,50,67,33,53,72,61,65,66,
                                         3,73,28,98,16,6,90,66,85,13,91,79,
                                         54,60,18,61,29,15,80,89,58,86,60,91,
                                         69,32,71,51,85,39,70,82,64,89,61,51,
                                         55,25,37,34,1,4,19,83,76,58,66,62,
                                         46,25,33,88,62,59,65,98,63,55,71,84,
                                         4,37,40,58,12,56,88,91,100,65,33,57,
                                         23,54,93,61,8,83,34,63,47,12,24,95,
                                         52,18,57,1,11,0,57,74,69,10,78,25,
                                         31,15,79,5,96,69,34,85,96,81,45,19,
                                         0,40,85,74,73,98,62,88,92,17,69,28,
                                         60,75,16,76,88,64,37,10,53,85,20,17,
                                         100,100,75,39,64,52,49,19,66,25,48,1,
                                         13,49,9,6,44,82,45,98,3,3,65,60,
                                         41,87,38,57,41,15,63,59,73,79,21,19,
                                         75,66,26,55,79,43,58,76,29,86,90,8,
                                         70,51,4,25,82,22,5,82,69,6,57,96,
                                         82,24,61,91,86,2,16,82,67,27,100,66,
                                         17,20,84,23,49,34,54,68,53,10,49,39,
                                         23,44,22,33,59,63,99,53,36,59,22,41,
                                         66,61,56,15,67,67,35,12,27,29,0,11,
                                         58,82,42,52,69,100,85,23,3,45,20,45,
                                         71,87,73,68,27,14,79,91,35,71,96,72,
                                         93,27,72,37,72,34,85,71,16,12,100,33,
                                         12,55,21,13,87,7,97,45,92,23,82,80,
                                         13,64,40,35,75,8,37,40,20,33,32,8,
                                         1,52,99,32,53,1,7,12,30,2,39,15,
                                         12,87,71,73,44,40,99,58,77,80,83,91,
                                         78,4,51,40,77,27,76,59,54,86,15,87,
                                         47,64,87,32,49,37,45,7,94,91,55,3,
                                         36,88,42,37,93,98,15,38,98,53,40,74,
                                         2,69,43,25,71,7,92,14,20,79,15,15,
                                         4,16,66,45,76,82,83,38,3,54,74,16,
                                         45,53,49,48,30,99,53,84,28,99,16,23,
                                         69,3,84,91,69,87,71,50,32,100,18,29,
                                         2,2,35,69,61,53,33,40,17,80,75,11,
                                         22,70,4,83,65,33,43,81,66,96,95,40,
                                         7,84,1,80,31,60,7,28,86,65,19,95,
                                         51,90,46,29,71,35,43,25,47,45,58,81,
                                         58,70,60,100,86,74,39,24,20,80,52,19,
                                         62,0,45,66,89,52,4,81,22,10,38,47,
                                         69,93,33,17,91,94,12,2,68,27,89,74,
                                         39,73,5,50,48,68,66,82,84,20,65,13,
                                         10,18,93,49,42,70,33,39,5,94,75,84,
                                         100,24,20,37,37,69,36,45,17,49,24,95,
                                         80,1,77,82,61,54,45,98,99,68,21,92,
                                         66,3,22,40,69,18,20,3,14,65,85,90,
                                         82,98,0,47,8,47,38,27,68,19,76,78,
                                         31,16,13,41,62,13,93,9,48,33,78,38,
                                         82,15,44,60,63,15,71,66,31,45,87,58,
                                         74,44,10,8,99,11,63,99,39,33,96,84,
                                         28,21,41,55,64,71,42,41,92,84,63,51,
                                         40,22,25,59,28,88,44,97,100,44,52,75,
                                         48,27,19,56,95,72,84,94,16,55,34,42,
                                         15,40,34,56,33,18,69,80,34,29,42,18,
                                         71,98,15,34,37,73,58,81,51,51,2,70,
                                         91,42,86,52,43,12,86,98,63,86,81,85,
                                         97,69,66,26,54,45,82,42,7,51,92,22,
                                         1,34,71,89,32,16,42,74,82,78,53,99,
                                         60,61,43,1,4,96,28,81,15,84,34,41,
                                         2,99,26,58,65,35,79,80,47,10,71,88,
                                         24,68,98,1,12,19,42,28,59,26,77,86,
                                         21,90,39,10,72,53,91,66,87,75,71,17,
                                         13,3,34,53,5,23,70,93,65,29,60,84,
                                         84,43,43,44,40,77,61,32,62,41,32,4,
                                         82,62,17,2,61,46,32,96,59,25,47,35,
                                         65,93,51,38,27,74,6,52,8,92,92,82,
                                         84,65,87,68,98,38,61,78,11,65,66,76,
                                         41,62,40,84,43,46,23,9,71,22,97,32,
                                         67,66,49,80,13,77,27,3,59,30,26,54,
                                         65,67,16,65,27,34,99,91,62,17,71,86,
                                         41,46,83,50,68,78,92,69,24,19,77,70,
                                         90,19,93,18,16,84,73,7,85,4,35,38,
                                         22,17,34,69,88,45,16,58,21,23,88,6,
                                         96,23,87,19,52,82,79,62,69,3,38,28,
                                         65,46,69,11,59,87,95,52,19,41,18,91,
                                         65,5,60,0,7,12,45,75,90,89,32,42,
                                         96,3,20,64,24,11,54,84,55,25,21,30,
                                         28,84,63,27,47,20,68,54,92,54,58,46,
                                         90,26,39,80,94,56,71,77,61,11,27,94,
                                         25,14,96,10,45,91,86,79,88,20,14,22,
                                         26,82,55,24,54,3,70,18,82,81,34,36,
                                         94,46,50,1,61,66,58,34,45,62,17,13,
                                         18,71,28,45,58,48,77,81,75,6,89,85,
                                         71,41,96,32,87,10,59,59,44,69,67,67,
                                         12,35,37,4,10,75,5,8,67,57,72,13,
                                         49,82,73,58,78,61,69,2,19,40,17,3,
                                         13,50,11,21,68,32,2,5,95,9,96,77,
                                         66,15,93,42,91,19,39,60,30,41,91,59,
                                         88,31,51,30,65,40,53,5,62,31,76,23,
                                         56,24,98,14,75,60,75,48,61,67,2,63,
                                         27,49,93,4,67,59,100,17,37,30,66,40,
                                         34,98,55,94,74,3,45,77,66,21,67,15,
                                         72,47,27,75,9,70,21,58,51,14,13,53,
                                         51,0,31,25,6,33,96,21,67,34,47,10,
                                         32,21,4,27,90,80,91,71,14,57,70,85,
                                         4,45,88,59,65,80,4,24,83,83,61,6,
                                         37,11,21,83,8,35,26,0,36,79,82,5,
                                         60,33,9,89,93,69,21,70,81,66,74,69,
                                         30,63,6,69,45,29,68,50,59,11,31,4,
                                         1,52,49,71,11,56,86,79,22,21,30,21,
                                         71,25,64,96,43,51,35,82,83,21,59,11,
                                         2,44,9,95,96,16,72,66,99,31,60,88,
                                         19,87,41,22,63,70,14,17,0,48,11,89,
                                         63,80,53,85,72,43,65,45,10,95,87,75,
                                         2,83,32,30,14,48,31,38,76,86,73,87,
                                         72,22,39,95,68,1,3,43,94,22,91,58,
                                         75,12,31,85,60,96,20,77,64,84,61,14,
                                         8,16,0,78,67,39,18,52,32,2,56,77,
                                         37,19,48,81,80,0,56,75,15,12,29,41,
                                         56,8,49,35,56,98,56,93,38,32,57,94,
                                         79,52,60,37,40,21,13,78,70,3,26,27,
                                         89,37,91,97,51,28,88,85,41,21,12,29,
                                         49,16,76,42,82,68,50,26,78,70,38,69,
                                         68,48,88,33,44,57,31,22,65,38,4,94,
                                         79,25,38,21,55,85,74,16,56,48,81,63,
                                         87,7,78,39,94,4,76,65,43,71,38,52,
                                         28,88,80,68,65,36,85,78,64,44,44,96,
                                         49,67,28,1,53,67,54,49,79,46,31,71,
                                         74,48,45,95,3,13,30,27,22,62,79,50,
                                         60,20,55,65,24,47,3,69,10,12,14,27,
                                         50,15,58,76,44,81,66,80,12,53,30,41,
                                         39,0,12,8,97,43,84,19,58,80,52,12,
                                         82,13,24,70,62,43,76,23,15,11,44,30,
                                         19,56,59,12,70,54,96,16,11,2,87,59,
                                         54,8,56,63,7,57,60,44,95,12,6,52,
                                         23,54,81,8,32,91,69,67,31,54,13,44,
                                         21,1,18,77,77,39,33,99,55,100,13,88,
                                         28,46,96,9,52,81,10,73,98,79,33,40,
                                         54,78,74,39,29,94,77,67,23,67,53,32,
                                         4,71,78,32,67,58,37,52,94,33,26,90,
                                         98,93,75,56,20,45,66,39,33,39,14,77,
                                         31,0,25,76,76,43,89,40,93,81,15,84,
                                         43,51,82,54,78,59,77,48,86,13,47,55,
                                         96,87,57,74,41,72,48,45,1,97,45,49,
                                         94,44,32,100,61,1,46,52,59,5,77,2,
                                         90,37,69,69,6,14,98,42,55,33,49,38,
                                         90,32,0,26,27,7,9,29,22,6,90,46,
                                         79,69,58,13,86,78,68,66,81,79,6,37,
                                         16,13,53,29,14,88,8,13,9,75,94,92,
                                         49,4,17,56,71,94,3,96,98,36,52,47,
                                         71,86,56,24,6,53,39,19,34,81,68,21,
                                         77,50,91,6,8,58,73,52,61,56,81,81,
                                         18,100,0,36,99,99,12,16,55,24,34,94,
                                         59,67,79,19,26,41,20,97,88,37,3,13,
                                         24,59,49,9,46,50,9,1,46,73,85,11,
                                         35,70,28,24,43,32,11,38,68,71,14,69,
                                         9,88,28,59,71,44,100,100,17,21,19,24,
                                         70,32,87,15,49,32,75,82,60,46,24,24,
                                         97,22,46,60,8,81,76,17,79,36,68,6,
                                         71,44,28,92,35,60,81,4,39,19,34,58,
                                         50,91,13,26,39,15,33,86,53,9,61,40,
                                         36,38,16,89,6,8,37,96,55,11,25,83,
                                         25,69,1,3,40,25,3,80,40,12,32,63,
                                         66,52,87,42,69,95,78,28,5,45,86,73,
                                         91,63,87,62,88,54,7,80,83,43,46,25,
                                         69,32,71,81,67,44,51,68,97,10,81,82,
                                         97,100,2,55,59,87,6,82,76,5,60,18,
                                         84,60,51,15,91,82,45,15,33,15,31,54,
                                         28,82,26,35,27,58,87,1,15,4,94,67,
                                         60,44,22,50,82,16,25,89};

static const signed short int dataY[SIZE_DATA]={77,38,22,39,96,55,36,54,55,71,55,25,
                                         11,50,48,47,27,77,69,94,76,73,98,90,
                                         62,33,98,40,91,30,93,94,100,42,70,11,
                                         24,94,34,23,10,58,22,28,92,99,28,39,
                                         79,52,59,58,5,35,92,37,88,11,80,5,
                                         35,99,59,43,89,8,97,49,67,65,55,95,
                                         40,53,11,15,89,87,35,15,90,7,66,16,
                                         31,41,73,40,28,33,78,86,34,1,86,36,
                                         21,72,35,99,61,35,58,66,96,91,94,9,
                                         98,70,16,34,34,50,1,22,50,11,79,47,
                                         51,96,71,88,0,94,71,0,8,7,2,91,
                                         5,80,40,81,16,2,2,62,6,98,2,75,
                                         13,56,98,6,25,96,76,19,63,25,28,4,
                                         47,57,4,25,4,39,67,64,61,57,88,67,
                                         88,98,12,53,90,51,9,13,39,51,30,45,
                                         10,10,0,23,3,31,65,30,4,6,39,0,
                                         80,26,0,0,39,21,49,25,96,56,11,55,
                                         63,12,43,44,22,75,31,5,10,17,53,56,
                                         5,65,90,11,100,19,99,77,57,60,2,43,
                                         100,63,77,92,22,74,90,79,21,26,76,65,
                                         8,94,24,25,62,7,16,62,87,12,65,53,
                                         15,47,71,15,17,74,76,76,13,37,62,2,
                                         85,51,60,43,40,33,69,40,7,54,50,29,
                                         42,12,50,63,53,100,66,18,40,74,59,25,
                                         32,70,92,11,17,34,15,58,87,87,90,20,
                                         48,33,28,95,52,50,19,66,21,73,3,84,
                                         78,22,1,67,93,91,17,90,92,39,19,80,
                                         19,3,95,37,17,51,20,66,28,59,88,3,
                                         100,87,76,81,89,46,5,48,7,82,15,69,
                                         66,75,85,71,57,1,38,15,40,15,59,68,
                                         6,13,29,29,95,80,18,43,22,49,75,46,
                                         95,55,93,24,82,60,67,17,59,50,88,4,
                                         82,65,17,12,88,75,51,80,13,22,12,24,
                                         67,44,51,7,58,5,2,21,16,27,69,51,
                                         97,88,74,50,76,42,26,33,28,16,62,37,
                                         99,50,40,41,4,8,25,95,46,15,6,93,
                                         90,6,55,24,92,62,9,92,91,97,60,9,
                                         82,15,21,97,34,28,30,80,46,9,53,43,
                                         70,46,4,76,71,83,52,69,2,98,13,41,
                                         32,27,13,49,9,5,24,80,3,18,22,44,
                                         0,20,13,45,20,0,47,91,15,10,34,68,
                                         17,76,83,32,14,65,27,36,14,72,2,67,
                                         17,27,65,51,94,81,8,29,47,16,93,14,
                                         92,16,23,22,27,89,66,85,88,48,26,62,
                                         68,59,62,50,5,37,91,1,46,39,21,36,
                                         49,66,88,41,36,86,19,32,17,96,57,55,
                                         34,9,81,90,20,78,80,62,39,32,93,80,
                                         56,51,51,5,35,95,59,11,28,78,29,50,
                                         92,6,84,46,43,2,36,73,50,46,58,1,
                                         73,52,6,43,54,33,89,28,29,26,65,59,
                                         100,86,77,21,49,69,61,59,13,1,79,96,
                                         76,51,36,32,36,51,76,39,5,31,58,22,
                                         3,40,53,69,31,16,53,49,86,0,61,43,
                                         49,64,75,48,45,10,52,93,38,69,7,63,
                                         71,67,22,5,84,31,73,55,21,23,4,74,
                                         80,68,56,52,73,42,31,92,91,78,63,11,
                                         14,0,3,99,72,66,76,100,63,52,85,2,
                                         3,22,96,65,16,21,1,63,2,11,80,54,
                                         78,18,79,66,33,39,23,63,66,18,6,89,
                                         48,93,19,35,34,27,8,59,99,56,34,54,
                                         49,34,26,21,80,26,14,55,89,60,56,57,
                                         76,20,10,36,11,89,47,27,97,37,38,56,
                                         82,77,84,50,56,17,82,44,22,8,68,75,
                                         73,4,26,27,21,9,16,93,55,90,50,65,
                                         53,75,20,21,59,11,28,67,24,98,15,22,
                                         72,34,95,62,11,47,85,3,85,16,81,95,
                                         98,79,47,19,78,23,7,62,37,21,43,49,
                                         41,63,72,64,24,60,12,62,89,51,27,37,
                                         41,19,55,4,90,54,92,33,40,0,9,9,
                                         37,47,78,96,36,52,4,73,55,46,81,68,
                                         36,42,94,97,5,3,58,80,34,91,66,41,
                                         14,36,69,14,0,14,26,30,8,100,47,54,
                                         5,33,97,87,3,70,91,25,59,65,93,9,
                                         77,42,82,99,89,79,53,8,1,9,7,14,
                                         73,90,43,91,36,33,39,48,8,46,13,45,
                                         62,44,95,85,31,79,80,81,17,96,8,6,
                                         85,21,44,37,73,95,4,80,78,21,83,8,
                                         70,82,64,79,94,7,36,74,77,42,31,9,
                                         38,22,28,62,80,29,27,82,48,82,72,96,
                                         56,72,40,12,53,67,41,36,18,34,59,38,
                                         33,92,65,1,42,74,34,77,64,5,93,48,
                                         47,46,66,45,55,95,99,17,96,41,23,68,
                                         34,41,98,55,9,66,53,90,27,33,3,82,
                                         44,51,10,27,47,63,46,2,52,74,89,36,
                                         20,53,83,49,82,79,69,84,15,82,39,84,
                                         26,31,9,59,78,10,34,28,88,3,62,35,
                                         58,57,56,49,24,86,100,71,66,82,51,83,
                                         72,9,68,1,39,94,89,34,9,66,55,8,
                                         29,83,83,32,5,54,78,81,40,54,29,13,
                                         34,24,74,87,46,35,93,51,97,14,65,7,
                                         93,57,97,44,48,56,68,14,63,18,88,35,
                                         89,49,51,37,9,21,18,1,23,64,34,70,
                                         43,16,85,42,70,2,20,86,47,80,59,97,
                                         78,86,56,68,8,62,48,66,65,63,65,32,
                                         73,73,75,51,98,85,15,62,76,58,69,82,
                                         44,40,62,43,52,54,1,95,47,46,97,37,
                                         82,67,24,92,85,89,86,90,94,89,81,52,
                                         62,7,69,69,92,63,64,43,24,8,50,23,
                                         33,99,38,66,58,8,62,57,33,66,25,52,
                                         81,35,5,25,17,1,9,72,11,56,21,17,
                                         78,6,26,98,41,58,43,4,40,67,5,60,
                                         62,59,64,43,88,38,45,60,75,11,3,14,
                                         49,74,73,22,78,27,94,94,67,24,17,57,
                                         11,61,35,40,98,15,93,35,27,40,15,15,
                                         41,73,26,63,81,65,57,24,51,51,61,98,
                                         100,89,39,61,9,39,59,25,17,28,11,21,
                                         96,34,47,17,98,70,62,61,14,28,22,93,
                                         57,34,32,1,37,28,5,73,99,53,35,22,
                                         66,20,39,26,15,38,27,25,43,73,11,65,
                                         97,26,65,12,81,37,89,78,42,60,36,96,
                                         37,9,100,100,41,68,48,50,21,83,60,9,
                                         17,46,88,19,3,92,90,38,81,18,50,47,
                                         8,10,86,87,100,91,49,23,50,79,43,69,
                                         30,45,95,78,7,22,60,9,6,91,46,18,
                                         69,99,50,45,94,74,39,54,2,41,44,11,
                                         80,65,28,6,2,80,4,57,8,39,49,41,
                                         46,42,57,98,22,89,21,26,34,66,68,66,
                                         29,6,96,21,19,51,91,43,32,78,4,66,
                                         75,66,21,28,30,64,34,26,0,43,75,91,
                                         100,0,88,54,14,78,16,18,56,47,41,29,
                                         42,39,71,30,33,36,63,34,39,84,44,10,
                                         76,72,40,93,46,79,81,24,94,77,21,76,
                                         69,11,59,5,97,94,24,91,52,11,80,24,
                                         88,71,56,27,1,83,31,57,46,18,52,65,
                                         0,40,63,66,97,52,6,41,93,96,14,87,
                                         82,70,27,99,95,84,60,51,14,18,43,30,
                                         74,71,90,23,43,60,41,88,30,58,4,93,
                                         94,60,24,3,64,1,72,6,68,49,20,57,
                                         59,28,16,53,35,35,41,20,63,37,28,53,
                                         81,70,99,1,34,26,15,5,37,88,88,13,
                                         62,20,51,11,35,87,87,17,21,42,13,41,
                                         19,9,50,82,43,61,51,57,94,45,84,19,
                                         52,2,46,71,86,91,11,67,65,94,44,69,
                                         99,73,98,24,66,28,20,75,76,94,3,57,
                                         60,4,77,12,28,11,57,43,63,3,49,6,
                                         15,50,76,48,61,49,38,34,57,76,57,65,
                                         30,63,55,64,74,85,98,15,59,94,58,90,
                                         55,90,7,24,37,16,24,49,40,90,73,53,
                                         89,48,5,23,55,86,70,31,56,42,34,95,
                                         58,35,12,42,36,63,60,85,24,27,81,24,
                                         58,36,97,85,96,29,54,85,49,87,24,1,
                                         100,39,32,50,12,71,11,15,64,30,27,12,
                                         60,68,23,6,40,39,0,85,95,81,39,73,
                                         14,47,27,23,13,53,85,64,61,2,59,64,
                                         90,96,36,33,88,84,25,82,94,10,58,29,
                                         53,96,61,44,11,23,97,63,87,20,47,44,
                                         80,41,92,86,54,41,14,56,39,96,63,16,
                                         93,53,5,6,10,17,7,84,22,49,49,23,
                                         56,76,59,26,53,57,84,54,50,54,78,61,
                                         9,48,75,84,61,97,25,9,54,34,69,72,
                                         12,72,65,86,35,3,79,76,26,95,99,60,
                                         72,88,59,37,78,48,20,17,38,45,94,82,
                                         79,1,5,32,57,14,99,70,39,82,94,70,
                                         3,63,70,20,52,77,44,45,4,38,27,76,
                                         99,63,32,38,1,19,44,21,12,72,54,5,
                                         61,55,31,68,54,40,27,44,14,88,76,5,
                                         37,60,6,67,57,52,11,92,30,61,43,5,
                                         32,97,76,85,73,62,88,75,13,50,21,84,
                                         17,49,89,23,36,72,23,14,84,57,100,82,
                                         3,57,70,64,93,63,38,43,94,33,73,86,
                                         16,70,84,95,80,33,88,41,16,17,21,82,
                                         43,3,80,32,29,96,41,10,73,56,54,5,
                                         34,25,36,26,70,11,56,19,10,51,69,24,
                                         76,79,100,43,49,65,12,96,90,55,22,9,
                                         2,33,64,14,7,30,41,23,36,61,65,57,
                                         46,25,4,4,45,5,23,89,78,62,80,93,
                                         58,47,57,39,64,68,61,69};

  switch(estado){
	 case 1:now=millis();estado++;
	        break; 
	 case 2:if((now-tPrev)> 50){	 
                      tPrev = millis();tramas=0;estado++;}
            estado--;
            break;
	 case 3:if(tramas++>4)estado++;else{estado=1;}break;
	 case 4:x=2*dataX[j]-100;                 // 0..100 -> -100..+100
	        y=2*dataY[j]-100;//case 4:150cycles.,optimized:2.5useg debug:4useg
	        Signal.RawX=x;
	        Signal.RawY=y;n=0;
	        datos[n++]=STX,datos[n++]=cmd;datos[n++]=len;
	        datos[n++]=(unsigned char)(((unsigned short int)x) >> 8);   // XH
	        datos[n++]=(unsigned char)(x & 0xFF);                       // XL
	        datos[n++]=(unsigned char)(((unsigned short int)y) >> 8);   // YH
	        datos[n++]=(unsigned char)(y & 0xFF);                       // YL
	        if(++j>=SIZE_DATA) j=0;
	        estado++;
	        break;
	 case 5:  /* CRC sobre CMD,LEN y datos; luego ETX */
	        datos[n]  =calculaCRC(&datos[1],2+LEN_DATOS);//opt/debug:10/25useg
	        datos[n+1]=ETX;
	        estado++;break;
	 case 6:if(solicitarRecurso(ID_vTask_2)){ i=0; estado++; }break;
	 case 7:  /* mete la trama byte a byte en la FIFO TX */
	        if(com.TxDisp.append(datos[i],&com.TxDisp)){
	            if(++i>=SIZE_TRAMA) estado++;}
	        break;
	 case 8:liberarRecurso(ID_vTask_2);
	        estado=3;break;
	 default:estado=1;break;
    }//fin switch-----------------------------------------------
}//fin prueba---------------------------------------------------


/* Comando deteccion de Producto, se envia cuando hay una deteccion 
 * uP---->IO Prod-Det STX,F5,len,AmpH,AmpL,AngH,AngL,FrecqH,FrecqL,G,CRC,ETX  */
static void vTask10_Comando_Deteccion_Prod(void){
static unsigned char estado10;
static unsigned char i,j;
const unsigned char cmd=CMD_DET_PROD;
enum{ SIZE_DATA=9,SIZE_PACKET=11};
const unsigned char len=8;
static unsigned char datos[14];
const unsigned short int dataAmp[SIZE_DATA]={  50, 135,789,1109,2220,331,555,612,722};
const unsigned short int dataAng[SIZE_DATA]={  30, 68, 23,   12,  11, 92,110, 44, 19};
const unsigned short int dataFre[SIZE_DATA]={1000,568,323,  612, 812,333,111,444,149};
const unsigned char      dataGan[SIZE_DATA]={  10, 56, 23,   12,  12, 33, 11, 44, 14};
static unsigned int contador;


    
	switch(estado10){
	    	case 1:i=0;estado10++;break;
	    	case 2:if(i>(SIZE_DATA-1)){i=0;}estado10++;break;
	    	case 3:if(solicitarRecurso(ID_vTask_10))estado10++;break;//0    1  2    3   4     5   6     7      8    9  10  11 
	    	case 4:datos[0]=STX;datos[1]=cmd;datos[2]=len;         //STX,F5,len,AmpH,AmpL,AngH,AngL,FrecqH,FrecqL,G,CRC,ETX
	    	       datos[3]=(unsigned char)(dataAmp[i] >> 8);// Enviar BYTE_XH (byte alto de X)
	               datos[4]=(unsigned char)(dataAmp[i] & 0xFF);
	               datos[5]=(unsigned char)(dataAng[i] >> 8);// Enviar BYTE_YH
	               datos[6]=(unsigned char)(dataAng[i] & 0xFF);
	               datos[7]=(unsigned char)(dataFre[i] >> 8);// Enviar BYTE_YH
				   datos[8]=(unsigned char)(dataFre[i] & 0xFF);
				   datos[9]=(unsigned char)(dataGan[i]);// Enviar BYTE_YH
				   estado10++;break;
	    	case 5:datos[10]=calculaCRC(&datos[1],10);//posicion del crc=10
	               datos[11]=ETX;j=0;estado10++;break;//Enviar BYTE_YL
	    	case 6:if(com.TxDisp.append(datos[j],&com.TxDisp))estado10++;break;
			case 7:if(++j<SIZE_PACKET){estado10--;}else{estado10++;}break;
			case 8:i++;estado10++;break;
			case 9:liberarRecurso(ID_vTask_10);
			 	 	estado10++;break;
			case 10:if(contador++>1000){contador=0;estado10++;}
			default:estado10=1;break;
	    }//fin switch-----------------------------------------------
}//fin vTask10_Comando_Deteccion_Prod-----------------------------






void vTask2_Receptor_Procesador_MCU_TFT_IO(void){
static uint8_t estado,estado2;
static uint8_t c;
static uint8_t buffer_patron[4];

	switch(estado){
		case 1:estado2=1;estado++;break;
		case 2:if(com.RxDisp.dequeue(&c,&com.RxDisp))estado++;break;
		case 3:switch(estado2){
				case 1:if(c==STX)estado2++;else{estado2=1;}break;
				case 2:if(c==CMD_IM_ALIVE_ANS)estado2++;else{estado2=1;}break;
				case 3:if(c==0xFF)estado2++;else{estado2=1;}break;
				case 4:if(c==ETX){Monitor_System_Diagnostico_LEDs(CMD_IM_ALIVE_ANS);}
					   else{estado2=1;}
					   break;
				default:estado2=1;break;}
			   estado=2;break;
		default:estado=1;break;}//fin switch---------------------
//task4---------------------------------------------------	
}//find de receptor de mcd tft io--------------------------------



void enable_Comms_TX(void){
	  IOUPserial_TurnRxOn();   
	  serial.vars.Flags.bitF.EnableComunicationsTX=TRUE;}
void enableIO_reciv(void){rxEnableFlag_IRQ=TRUE;}
void disableIO_reciv(void){rxEnableFlag_IRQ=FALSE;}


/* 
 *  version 300322-930     restructuracion completa*/
void IOUP_BOARD_SERIAL_CONTROLLER(void){

	IOUP_BOARD_TRANSMISSION_CONTROLLER();
	pop_DDSpacket_to_FIFO_serial_TX_IOUP();//METER Comandos de dds al fifo de transmision
    
	
	
	IOUP_RECEPTION_COMUNICATIONS_CONTROLLER();    
}//fin del controlador principal de transmision de datos----------------------------------------





/* Transmite todo el buffer FIFO completo de espera de Serial, 
 *  debe ir antes de cada comado que mete a la fifo serial
 *  version  280322-1713     estructura de datos a serial.rx|tx|vars
 *  version  300322-919      nombre y reorganizacion general
 *  version  300322-924      cambia nombre del method
 *  version  310322-1012     cambia reenvio de ACK en vacio
 *  version  310322-1251     control de errores, led error. comms
 *  version  060422-1514     constante de aaCK, cambio de 14 a 2 seg
 *  version  070422-1042     estructiura de datos de error y control de ans
 *  */ 
void IOUP_BOARD_TRANSMISSION_CONTROLLER(void){
word n;
static unsigned char count; 
static unsigned char i;
const unsigned char TIME_ACK=3;//tiempo en segundos de mandar ACK
const unsigned char TIME_AWAIT=3;//TIMEPO DE espera antes de marcar ERROR, son vueltas,
	  if(serial.tx.ncount>0){
			if(sizeof1(&buffer1[0],SIZE_BUFFER1)==0){
				__asm(nop);__asm(Halt);__asm(nop);}
			if(IOUPserial_GetCharsInTxBuf()==0)
	 			 if(!serial.vars.Flags.bitF.FreeBuffTX)
					  if(count++>20){
						  serial.vars.Flags.bitF.FreeBuffTX=TRUE;
						  count=0;}
			if(serial.vars.Flags.bitF.FreeBuffTX){
				serial.vars.Flags.bitF.FreeBuffTX=FALSE;	
			    IOUPserial_SendBlock(&buffer1[0],serial.tx.ncount,&n);
			    if(serial.vars.var.ncountNopeAns<250)
			    	    serial.vars.var.ncountNopeAns++;//mandamos datos
			    serial.vars.var.timercomms=0;//conteo a 0 de monitor de canal
				serial.tx.resetFIFO(&serial.tx);}}
	  else{if(serial.vars.var.timercomms>TIME_ACK){//manda Acknowkledge cada TIME_ACK segundos
	    	        Transmission_Acknowledge();//mandar: "aqui estamos"
	    	       	serial.vars.var.timercomms=0;
	    	       	if(serial.vars.var.ncountNopeAns>TIME_AWAIT)
	    	       	     e.ERROR.bits.aLed4_Comm_Warnning_Sys=1;// .LEDS|=0x01;//ERROR_RECEPCION_ACK_IO;                
	                 }}    
	  
}//fin  IOUP_BOARD_TRANSMISSION_CONTROLLER------------------------------------




/*  Transmite comando de ggraficacion
 *  stx=03h,CMD=13h,xh,xl,yh,yl,ETX=02h
 *     version-1   */
void pop_DDSpacket_to_FIFO_serial_TX_IOUP(void){
signed short int x,y,seguro=-100;
const unsigned char SIZE_CMD=4; //tamaño del comando 
unsigned char bytes[SIZE_CMD],i;
	   
l1:  if(pop_FIFO_CMD_DDS(&x,&y)){       
		   if((x!=0)&&(y!=0)){      
			  serial.tx.appendByte(STX,&serial.tx);
			  serial.tx.appendByte(CMD_DDS,&serial.tx);
			  getBytes_from_SSInt(&bytes[0],&bytes[1],x);
			  getBytes_from_SSInt(&bytes[2],&bytes[3],y);
			  for(i=0;i<SIZE_CMD;i++)
				 serial.tx.appendByte(bytes[i],&serial.tx);
			  i=getCheckSUM(CMD_IN3UP_GOTIS,&bytes[0],SIZE_CMD);
			  serial.tx.appendByte(i,&serial.tx);
			  serial.tx.appendByte(ETX,&serial.tx);}
		   if(seguro++>0){	   
				__asm(Halt);//debug Error de ingenieria de software
				__asm(nop);}
		   goto l1;}//vaciar la fifo
}//fin comando  DDS meter a  buffer el paquete o los paquetes---------




/*  FIFO MANAGEMENT+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++*/



void init_FIFO_comms_IOUP(void){
	
	    FIFO_IUComms[0].MaquinaEstados=NODO_FREE;
	    FIFO_IUComms[0].next=&FIFO_IUComms[1];
	    FIFO_IUComms[0].prev=&FIFO_IUComms[SIZE_FIFO_IOUP-1];
	  
	    //FIFO_IUComms[0].status=NODO_FREE;
	    FIFO_IUComms[SIZE_FIFO_IOUP-1].MaquinaEstados=NODO_FREE;
	    FIFO_IUComms[SIZE_FIFO_IOUP-1].next=&FIFO_IUComms[0];
	    FIFO_IUComms[SIZE_FIFO_IOUP-1].prev=&FIFO_IUComms[SIZE_FIFO_IOUP-2];
	    
	    //FIFO_IUComms[SIZE_FIFO-1].status=NODO_FREE;
	    for(iuComms=&FIFO_IUComms[1];iuComms<=&FIFO_IUComms[SIZE_FIFO_IOUP-2];iuComms++){
	    	//iuComms->status=NODO_FREE;
	        iuComms->MaquinaEstados=NODO_FREE;
	        iuComms->next=iuComms+1;
	        iuComms->prev=iuComms-1;
	        iuComms->MaquinaEstados=NODO_FREE;}//fin for
	        iuComms->next=&FIFO_IUComms[0];
	        iuComms->prev=&FIFO_IUComms[SIZE_FIFO_IOUP-2];
	        
	    
}//FIN de initzializatione de la FIFO comunication to processor



/* LIBRERIA  COMUNICACION IO-UP
 *  insertar un nodo en la cola de la FIFO
 * version  1.0.5 */
void insertFIFOcommsIOUp(struct COMMs_IOUP datos){
  static struct COMMs_IOUP *p;//debug quitar el static
  unsigned char j=0;
	p=iuComms;
	if(serial.vars.Flags.bitF.EnableComunicationsTX){	
		if(p->MaquinaEstados==NODO_FREE){
			p->MaquinaEstados=datos.MaquinaEstados;
			//p->ndatos=datos.ndatos;
			//for(i=0;i<datos.ndatos;i++)
		        //p->datos[i]=datos.datos[i];}
			p->xh=datos.xh;
			p->xl=datos.xl;
			p->yh=datos.yh;
			p->yl=datos.yl;}
		else{
l62:        if((p->MaquinaEstados==NODO_FREE)&&(p->prev->MaquinaEstados!=NODO_FREE)){//buscamos el ultimo nodo de la FIFO
				 //p=p->prev;
				 p->MaquinaEstados=datos.MaquinaEstados;
				// p->ndatos=datos.ndatos;
				 //for(i=0;i<datos.ndatos;i++)
                     //p->datos[i]=datos.datos[i];}
				 p->xh=datos.xh;
				 p->xl=datos.xl;
				 p->yh=datos.yh;
				 p->yl=datos.yl;}
			 else {p=p->prev;
				   if(j++<SIZE_FIFO_IOUP+10) //debug
					   goto l62;}  
		}}//fin else
}//insert FIFO comunications uProcessor--------------------------------------------------


struct COMMs_IOUP popFIFOcommsIOUp(void){//POP from the FIFO top
static struct COMMs_IOUP r,*p,*ptail;//debug quitar el static	
       p=iuComms;
       ptail=iuComms->prev;
       if(serial.vars.Flags.bitF.EnableComunicationsTX){
l145:      if(p->MaquinaEstados==NODO_FREE){
	         if(p==ptail){
	        	  iuComms->MaquinaEstados=NODO_FREE;
	        	  r.xh=iuComms->xh;r.xl=iuComms->xl;
	        	  r.yh=iuComms->yh;r.yl=iuComms->yl;
	        	  return r;}
	         else { p=p->next;
    	            goto l145;}}
           else{if(p->MaquinaEstados==READY){
        	         p->MaquinaEstados=NODO_FREE;
        	         r.xh=p->xh;r.xl=p->xl;
        	         r.yh=p->yh;r.yl=p->yl;
        	        return r;}
                }//fin else
       }//fin enable------------------------
}//end fin de la pop del FIFO de transmision, datos del ADC


/*insertOnTopFIFO_IOUPcomms  inserta con prioridad
 *    LIBRERIA PROCESADORAA  IO
 *      version  2.0.0    */
void insertOnTopFIFO_IOUPcomms(struct COMMs_IOUP data){
	 if(iuComms->MaquinaEstados==NODO_FREE){
		 //iuComms->ndatos=data.ndatos;
		 iuComms->MaquinaEstados=READY;//data.MaquinaEstados;
		 //for(i=0;i<iuComms->ndatos;i++)
			// iuComms->datos[i]=data.datos[i];
		 iuComms->xh=data.xh;
		 iuComms->xl=data.xl;
		 iuComms->yh=data.yh;
		 iuComms->yl=data.yl;
	    }//endif 
	 else{
		 if(iuComms->prev->MaquinaEstados==NODO_FREE){
			 //iuComms->ndatos=data.ndatos;
			 iuComms->MaquinaEstados=READY;//data.MaquinaEstados;
			 //for(i=0;i<iuComms->ndatos;i++)
			 	//		 iuComms->datos[i]=data.datos[i];}
			 iuComms->xh=data.xh;
			 iuComms->xl=data.xl;
			 iuComms->yh=data.yh;
			 iuComms->yl=data.yl;}
		 else 
			  eLog(CODE_ERROR_FIFO_FULL);
	 }//endelse
}//end insert on top of FIFO communications



/*  END  FIFO MANAGEMENT+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * +++++++++++++++++++++++END FIFO MANAGEMENT+++++++++++++++++++++++++++++++++++++++++++++++++*/


/*  CONTROLADRES MAESTROS DE COMUNICACIONES PROCESADORA-ENTRADAS/SALIDAS++++++++++++
 *   +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++ */
/*  CONTROLADRES MAESTROS DE COMUNICACIONES PROCESADORA-ENTRADAS/SALIDAS++++++++++++
 *   +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++ */




/*  INTERRUPT SERVICE ROUTINE 
 *     cada vez que recibe un caracter
 *     GUARDA EL DATO EN  una FIFO            
 *          version  5.0.10         */
void IOrecv_char_ISR(unsigned char c){
//struct COMMs_IOUP RXdata[];
static unsigned char i;	
  if(rxEnableFlag_IRQ){
	           if((c&0x80)==0x80)
	        	     IOins.byteH=c;
	           else  IOins.byteL=c;
        }//end flag
}//fin de recepcion de char de la IO INTERRUPT SERVICE ROUTIN----------------------------------


void MonitorCentralEntradas(void){
static unsigned char byteH0,byteL0;

       if(byteH0!=IOins.byteH){
    	   byteH0=IOins.byteH;
    	   if((byteH0&0x80)==0x80){   //1000 0000
              if((byteH0&0x40)==0x40)
                   IOins.Tacho=TRUE;
              else IOins.Tacho=FALSE;
              if((byteH0&0x20)==0x20)
    		       IOins.Gatin=TRUE;
              else IOins.Gatin=FALSE;
              if((byteH0&0x10)==0x10)
            	  IOins.SysCHK=TRUE;
              else IOins.SysCHK=FALSE;
              if((byteH0&0x08)==0x08)
            	  IOins.PackCHK=TRUE;
              else IOins.PackCHK=FALSE;
              if((byteH0&0x02)==0x02)
            	  IOins.ResetSW=TRUE;
              else IOins.ResetSW=FALSE;
    		  if((byteH0&0x01)==TRUE)
    			  IOins.Aux1IN=TRUE;
    		  else IOins.Aux1IN=FALSE; }}
       if(byteL0!=IOins.byteL){
    	   byteL0=IOins.byteL;
    	   if((byteL0&0x00)==0x00){
    		 if((byteL0&0x40)==0x40)
    			 IOins.gotis=TRUE;
    		 else IOins.gotis=FALSE;
    		 if((byteL0&0x20)==0x20)
    			 IOins.askdat=TRUE;
    		 else IOins.askdat=FALSE;
    		 if((byteL0&0x10)==0x10)
    			 IOins.LockSW=TRUE;
    		 else IOins.LockSW=FALSE;
    		 if((byteL0&0x08)==0x08)
    			 IOins.Aux2IN=TRUE;   //aqui falta poner los 3 bits de requerimientos de datos
    		 else IOins.Aux2IN=FALSE;}}
       
 
	
	
}//fin del monitor central de las entradas centrales de entrada-----------------------------------

//metodo para enviar los datos para graficas el Adc
unsigned char Comm_DDS_FIFO(signed short int datax,signed short int datay){
const signed short int x[]={-11, 22,  35,  -8,  -9, 254, 1123,-3421};
const signed short int y[]={ 22,-93,   4,   3, -34, -5,  234,   213};
static signed short int j,h,v;
static unsigned char i;	// FFF5 0016 0023 FFF8 FFF7 00FE 0463 F2A3
                        // 0016 FFA3 0004 0003 FFDE FFFB 00EA 00D5	
                         //  E2


    if(++h>1000){
    	h=0;
        if(++v>500)
             v=0;}
    datax=h-500; datay=v-200;
    if(serial.vars.Flags.bitF.DDS_ACTIVA){
	    dds.append(datax,datay);//   serial.appendDDS(datax,datay
  }
	
	
}//fin del metodo de envio de datos para graficar--union------------------------------


//busca si esta repetido el valor que se quiere transmitir
unsigned char isRepeated(signed short int x,signed short int y){
const unsigned char SIZE11=200;
static signed short int xx[SIZE11];
static signed short int yy[SIZE11];
unsigned char i;
static unsigned char ii;

        for(i=0;i<SIZE11;i++)
        	 if(yy[i]==x)
        		 goto is339;
        goto is345;
is339:  for(i=0;i<SIZE11;i++)
         	 if(yy[i]==x)
         		 return TRUE;
is345:  if(ii>(SIZE11-1))//hace una cola circular
        	ii=0;
        xx[ii]=x; yy[ii++]=y;
        return FALSE; //la y no hay igual
}//fin is repeated 




unsigned char swapNibbles(unsigned char x){
	 return((x&0x0F)<<4 | (x&0xF0)>>4);
}//fin de swap nibbles--------------------------------------------------------

unsigned char  SemaforoTX(unsigned char s, char modo){
static 	unsigned char Semaforo_TX;
   if(modo=='w'){
	  if(s==TRUE) 
	    Semaforo_TX=TRANSMITED; 
	  else 
		Semaforo_TX=NO_TRANSMITED;
      return 0;}
   else
	   return Semaforo_TX;
}//


unsigned char isGotisEnabled(void){
	 return TRUE;//DEBUG
     if((RXdata[1]&0x80)==0x00){//es el byte correcto?
    	 if((RXdata[1]&0x40)==0x40)//is enabled?
    	         return TRUE;
    	 else return FALSE;}         
     else{ 
    	 if((RXdata[0]&0x80)==0x00){//entons se voltearon los bytes 
    		 if((RXdata[0]&0x40)==0x40)//is enabled?
    			 return TRUE;
    	     else return FALSE;}
    	 else
    		  eLog(CODE_ERROR_COMM_IO_RX);
         }//fin else	
return 0;     
}//is gotis enabed? -------------------------------------------------



/*bytes de Recepcion UP:  A,B
*                MSN(7)       6    5     4      3       2       1       0
*      bits de A:  --1-- ,TACHO,  Gatin, SysChk,PackCHk,ResetEn,ResetSW,AuXin
*      bits de B:  --0-- ,GOTIS,ASK-Dat,Lock-SW, Aux2IN,datReq0,datReq1,n/a
* 
*      datReq0   datReq1:
*         0           0:Solo valores ADC
*         0           1:parametros de display, sensibilidad, phase, altura, ganancia
*         1           0:Reporte,
*         1           1:Respaldo de Productos
*/
unsigned char  getANS_DATOS(void){
unsigned char c;
         if((RXdata[0]&0x80)==0x00){
              c=RXdata[0]&0x06;  //0000 0110
        	  goto swloop;} 
         else{if((RXdata[1]&0x80)==0x00){
        	     c=RXdata[0]&0x06;  //0000 0110
        	     goto swloop;} 
              else{
            	  eLog(CODE_ERROR_COMM_IO_RX);
                  return 0; }}
swloop:   switch(c){
              case 0x00:return 0x00; //IOouts.ANS_DATOS=0x00;  //0000 0000
            	        break;
              case 0x02:return 0x02; //IOouts.ANS_DATOS=0x02;	  //0000 0010
            	        break;
              case 0x04:return 0x04; //IOouts.ANS_DATOS=0x04;	  //0000 0100
            	        break;
              case 0x06:return 0x06; //IOouts.ANS_DATOS=0x06; 	  //0000 0110
                        break;
              default:eLog(CODE_ERROR_0006);
            	      break;
           }//endswithc         
	
}//fin get answer datos--------------------------------------------



/*  fin CONTROLADRES MAESTROS DE COMUNICACIONES PROCESADORA-ENTRADAS/SALIDAS+++++++++++++++++++++++++++++++++
 *   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
++++++++++++++++++++ +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++ */

/*  fin CONTROLADRES MAESTROS DE COMUNICACIONES PROCESADORA-ENTRADAS/SALIDAS+++++++++++++++++++++++++++++++++
 *   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
++++++++++++++++++++ +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++ */

/*  fin CONTROLADRES MAESTROS DE COMUNICACIONES PROCESADORA-ENTRADAS/SALIDAS+++++++++++++++++++++++++++++++++
 *   ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
++++++++++++++++++++ +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++ */





/*Insercion de un numero proveniente del procesamiento del
 * ADC para ser transmitido al  Goptix    
 * lo mete a unas fifos y una maquina de de interrupciones los va transmitiendo
 *  con su control de protocolo, claro  
 *  transmite la informacion del DSP ala IO */
void Tx_DSP2IO(signed short int x1,signed short int y1){   
struct COMMs_IOUP nodo;	
sword16 sWord; 
	//signed short int x2=(signed short int)0x1234 ,y2=(signed short int)0x5678;//debug	
 if(serial.vars.Flags.bitF.EnableComunicationsTX){	 
	if(serial.IO.Salidas.bitA.Gotis==TRUE){ //las transmisiones al IO estan activadas? 
			nodo.MaquinaEstados=READY;//esta listo el nodo para ser transitido
			//nodo.datos[0]=READY;
			sWord.coord16=x1;
			nodo.xh=sWord.byte[_HI_];
			nodo.xl=sWord.byte[_LO_];
			sWord.coord16=y1;
		    nodo.yh=sWord.byte[_HI_];
			nodo.yl=sWord.byte[_LO_];
			//nodo.ndatos=5;
		    insertFIFOcommsIOUp(nodo);}}
	        
}// transmision to IO tarjeta------------------------------------------------------------






/*************************++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * ++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 * +++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
     CONTROLES DE SALIDAS Y ENTRADAS DE HARDWARE A NIVEL NUCLEO++++++++++++++++++++++++++++++++++
+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++*/

unsigned char PIN_CTS_UART0(void){
        //if(((unsigned char)(getReg8(SETUA) & 0x08))==0x08)
	    if((CTS_UART0_GetVal() & 0x08)==0x08)
        	return TRUE;
        else return FALSE;
        
}//fin  read CTS  port from the UART0 belonging to UP-IO  control comunications


//Description	Resource	Path	Location	Type
//fined : "Rechazo_Salida" Referenced from "detectionAnalisis" in	39_16_49_IN1UP		 	C/C++ Problem


/* deteccion es la deteccion en tiemo real en cada instante
 * y con timers y controladores activa el tren de 
 * rechaos que se guardan en la fifo, aqui se van 
 * guardar en la fifo, y en tiempo real el 
 * sistema operativo los va a ir sacando.
 * */
void ReleRechazo(unsigned char status){
unsigned char dato[7];//={STX,0x05,CMD_RELE_FALLA_FLASH,1,status&0x7F};	
unsigned char crc;

	if((status&0x80)==0x80){//comando flash de testing prueba menu
		 RTS_UART0_PutVal(FALSE);
		 serial.IO.Salidas.bitA.Rechazo=0;
		 dato[0]=STX;dato[1]=0x05;//lenght
		 dato[2]=CMD_RELE_RECHAZO_FLASH;//comando de flash falla
		 dato[3]=2;// Numero de pulsos flash
		 dato[4]=status&0x7F; //sacamos la duracion delos pulsos
		 serial.tx.appendByte(dato[0],&serial.tx);
		 serial.tx.appendByte(dato[1],&serial.tx);//len
		 serial.tx.appendByte(dato[2],&serial.tx);//COMANDO RELLE ALARMA ON
		 serial.tx.appendByte(dato[3],&serial.tx);//solo 1 flash
		 serial.tx.appendByte(dato[4],&serial.tx);//duracion 1500mseg
		 crc=getCheckSUM(dato[2],&dato[3],2);
		 serial.tx.appendByte(crc,&serial.tx);//CRC
		 serial.tx.appendByte(ETX,&serial.tx);
	     RTS_UART0_PutVal(TRUE);}
	else{serial.IO.Salidas.bitA.Rechazo=status&0x01;//filtramos y vaciamos estado
		 RTS_UART0_PutVal(serial.IO.Salidas.bitA.Rechazo);}
}//funcione de encapsulacion para de manejo de salidas de la Tarjeta IO




        
void ReleFalla(unsigned char status){
unsigned char dato[7];//={STX,0x05,CMD_RELE_FALLA_FLASH,1,status&0x7F};
unsigned char crc;
     dato[0]=STX;dato[1]=0x05;//lenght
     dato[2]=CMD_RELE_FALLA__FLASH;//comando de flash falla
     dato[3]=1;// Numero de pulsos flash
     dato[4]=0x32; //duracion delos pulsos
	 if((status&0x80)==0x80){
		 serial.tx.appendByte(dato[0],&serial.tx);
	  	 serial.tx.appendByte(dato[1],&serial.tx);//len
	 	 serial.tx.appendByte(dato[2],&serial.tx);//COMANDO RELLE ALARMA ON
		 serial.tx.appendByte(dato[3],&serial.tx);//solo 1 flash
		 serial.tx.appendByte(dato[4],&serial.tx);//duracion 1500mseg
		 crc=getCheckSUM(dato[2],&dato[3],2);
		 serial.tx.appendByte(crc,&serial.tx);//CRC
		 serial.tx.appendByte(ETX,&serial.tx);
		 serial.IO.Salidas.bitA.Fail=0;}
	 else{		   
		 serial.IO.Salidas.bitA.Fail=status;
		 if(status){serial.tx.appendByte(STX,&serial.tx);
					serial.tx.appendByte(0x03,&serial.tx);//len
					serial.tx.appendByte(CMD_RELE_FALLA_ON,&serial.tx);//COMANDO RELLE ALARMA ON
					serial.tx.appendByte(CMD_RELE_FALLA_ON_CRC,&serial.tx);
					serial.tx.appendByte(ETX,&serial.tx);}
		 else{serial.tx.appendByte(STX,&serial.tx);
			  serial.tx.appendByte(0x03,&serial.tx);//len
			  serial.tx.appendByte(CMD_RELE_FALLA_OFF,&serial.tx);//COMANDO RELLE ALARMA ON
			  serial.tx.appendByte(CMD_RELE_FALLA_OFF_CRC,&serial.tx);
			  serial.tx.appendByte(ETX,&serial.tx);  }}
}//fin ReleFalla-------------------------------------------

void ReleAlarma(unsigned char status){
	    serial.IO.Salidas.bitA.Warnning=status;}
void ReleBloqueo(unsigned char status){
	    serial.IO.Salidas.bitA.Lock=status;}
void SalidaPHVF(unsigned char status){
	    serial.IO.Salidas.bitA.PFVE=status;}
void SalidaAux(unsigned char status){
	    serial.IO.Salidas.bitA.Aux_out=status;}


unsigned char getTacho(void){return serial.IO.TACHO;  }
unsigned char getGatin(void){return serial.IO.Ent.bitB.GATING;  }
unsigned char sysCHK(void)  {return serial.IO.Ent.bitB.SYS_CHK; }
unsigned char packCHK(void) {return serial.IO.Ent.bitB.PACK_CHK;}
unsigned char Aux1IN(void)  {return serial.IO.Ent.bitB.AUX1; }
unsigned char Aux2IN(void)  {return serial.IO.Ent.bitB.AUX2; }
unsigned char LockSW(void)  {return serial.IO.Ent.bitB.LockSW; }
unsigned char ResetSW(void) {return serial.IO.Ent.bitB.ResetSW;}



void IN3UP_test(void){
//static unsigned long int count;
//const unsigned char STX=0x03,ETX=0x02;
//const unsigned char CMD_DDS=0x13;
//const unsigned char SIZE_CO=14;
//word n;
//unsigned char a[]=" Hola ely ";
//unsigned char b[]={STX,CMD_DDS,0x32,0x00,0x32,0x00,0x88,ETX};
//unsigned char c[]={"123456789"};
//signed short int x[SIZE_CO]={-301,500,32,15,-25,99,-88,192,102,-56,-43,45,22,-66};
//signed short int y[SIZE_CO]={ 22,13,-123,44,-12,-34,78,-73,22, 43, -22,34,12,56};
//unsigned char d[8];
//unsigned char h,l;
//static unsigned char i;
//    if(++count>4825){//con 50000 se envian cada 2.5seg
//    	count=0;
//    	if(i>SIZE_CO)
//    		i=0;
//    	d[0]=STX;d[1]=CMD_DDS;
//    	convert_SI_byte(&h,&l,x[i]);
//    	d[2]=h;d[3]=l;
//    	convert_SI_byte(&h,&l,y[i++]);
//    	d[4]=h;d[5]=l;
//    	d[6]=getCRC3(&d[1],6);
//    	d[7]=ETX;
//    	IOUPserial_SendBlock(&d[0],sizeof(d),&n);
//    }
}//fin IN3UP test ------------------------------------------------

/* cnversion de signed int a byte dvidiendo el valor a 2 bytes */
void convert_SI_byte(unsigned char *h,unsigned char *l,signed short int a){
union _valor_{
  signed short int signo;
  unsigned char   byte[2];
}v;
        v.signo=a;
        *h=v.byte[0];
        *l=v.byte[1];
}//fin conversion de SIGNED INT  a bytes--------------------------

/* obtener el CRC, parameter pointer de los parametros
 * y comando, n: es e numero de bytes desde el primero*/
unsigned char getCRC3(unsigned char *p,unsigned char n){
unsigned char i,suma=0,ret;
	for(i=0;i<n;i++){
		 suma+=*(p+i);}
	ret=((unsigned char)~suma);	
return ret;
}//fin get CRC ----------------------------



/// nos regresa el numero de byet a enviar en funcion del comando contando el comando
unsigned char getLenghtCMD(unsigned char comando){
unsigned char ret;	
      comando&=Mask_CMD;  
      switch(comando){
    	  case CMD_GOTIS_XY: ret=5;//<stx><cmd><xl,xh,yl,yh,><etx>
    	                     break;
    	  default:ret=0;break;
      }	//fin de switch-------------------------
	      
return ret;
}//fin de obtener numero de bytes de un comando a enviar.





/*prcesar los bytes que llegron en la recepcion serial para
//ejecutar comandos los procesamos de manera operativa
//protocolo
//  STX,LEN,CMD,PARAM0,..PARMn,CRC,ETX
   version 3 */
void IOUP_RECEPTION_COMUNICATIONS_CONTROLLER(void){
static unsigned char estado,estado0,cmd,len;	
unsigned char a;	
static unsigned char (*fp)(unsigned char,unsigned char,unsigned short int);//comando a procesar
static unsigned short int sum;//para el crc
static unsigned char i;
word n;
IOUPserial_TError e;
const BUFF_SIZE =50;
static unsigned char  buff[BUFF_SIZE];
//static unsigned char  buff2[BUFF_SIZE];

#if (SIZE_BUFFER1>30)
  #define LIMIT 15
#else
  #define LIMIT SIZE_BUFFER1-(SIZE_BUFFER1/2)
#endif
	
   if(!estado){  
    if(IOUPserial_GetCharsInRxBuf()>15){
       switch(IOUPserial_RecvBlock(&buff[0],sizeof(buff),&n)){
    	  case ERR_OK:estado=1;break;
    	  case ERR_SPEED://This device does not work in the active speed mode
    	  case ERR_RXEMPTY://The receive buffer didn't contain the requested number of data. Only available data has been returned.
    	  case ERR_COMMON://common error occurred (the GetError method can be used for error specification)
    		              IOUPserial_GetError(&e);
        		          if(e.errName.OverRun){
    		            	        IOUPserial_TurnRxOff();
    		            	        estado=1;}
						  else{if(!(e.err)){
    		            	        estado=1;}//__asm(nop);} 
    		                   else{if(e.errName.OverRun){
   		            	                  IOUPserial_TurnRxOff();
   		            	                  estado=1;}
    		                        else{__asm(nop); 
										__asm(Halt);
										__asm(nop);}}}
    	                  break;}}}//fin if------------------------------------
   
    switch(estado){
      case 0:enable_Comms_TX();break;
	  case 1:i=0;estado++;break;
lx4c: case 2:if(i<BUFF_SIZE){
				 if(buff[i]!=STX){
					  if(++i<BUFF_SIZE)
							  goto lx4c;
					  else {estado=0;}}
				 else{cmd=buff[i];
					  estado++;}}
			 else{estado=0;}
             break;
	  case 3:if(++i<BUFF_SIZE){
				  len=buff[i];
				  if(len>0){
					   cmd=0;sum=0;
					   estado++;}
				  else{if(++i<BUFF_SIZE)
				    	   estado=0;
				       else estado=2;}}
			 break;
	  case 4:if(++i<BUFF_SIZE){
		           a=buff[i];
	               if(cmd==0){//estmos en byte comando
	            	   sum=cmd=a;//para guardar el tercer byte del paquete
	            	   fp=Buqueda_de_Comandos_RX(cmd);//comndo a procesar,regresa apuntador a funcion de comando
	            	   if(is_Longitud_wrong(cmd,len)){
	            	            estado=2;}
	            	   len--;
	            	   break;}
	               else{sum+=a;
	                    fp(len,a,sum);}
	               if(!(--len))
	                    estado=2;}
	  	  	  else estado=2;
	          break;
	  default:estado=0;break;}
}//fin IOUP_RECEPTION_COMUNICATIONS_CONTROLLER----------------------------------



// version:28-03-22-1448
unsigned char is_Longitud_wrong(unsigned char cmd,unsigned char len){
	
	switch(cmd){	 
	case CMD_RELE_FALLA_ON:      //      0x14//03 03 14 13 02
	case CMD_RELE_FALLA_OFF:     //0x15//03 03 15 E4 02
	case CMD_RELE_ALARMA_ON:     //0x16//03 03 16 E3 02
	case CMD_RELE_ALARMA_OFF:    //0x17//03 03 17 E2 02
	case CMD_RELE_LOCK_ON:      // 0x18//03 03 18 E1 02
	case CMD_RELE_LOCK_OFF:      //0x19//03 03 19 E0 02
	case CMD_TX_ACK_UPIO:
		                   if(len==0x03)
		                	    return FALSE;//isnt wrong
		                   break;
            //cc: CRC cuenta apertir del comando  //3,5,1A,32,1E,2 Delay:5seg,duration:3seg
	case CMD_RELE_FALLA__FLASH:
	case CMD_RELE_ALARMA_FLASH:
    case CMD_RELE_LOCK_FLASH:
	case CMD_RELE_REJECT_CONFIG: // 0x1A//03 05 1A aa bb cc 02  aa:rechazo en 255*100=25.5segundos  bb:delay
                                if(len==0x05)
                                	 return FALSE;//nothing is wrong
                                break;
	
	default:return TRUE; break;	}//fin switch, true somthing is wrong
return TRUE;	
}//



/*busqued de comandos de recepcion, 
 param c. numero de comando num hexadecimal
*  regresa un appuntador a una funcion con parametro uchar
*  // version:28-03-22-900 */
unsigned char (*Buqueda_de_Comandos_RX(unsigned char c))(unsigned char,unsigned char,unsigned short int){
	
	  switch(c){//				    return Commando_Rele_Falla_Flash; break;
	   case CMD_RELE_FALLA_ON:  //return Comando_Rele_Falla_ON;  break;
	   case CMD_RELE_FALLA_OFF: //return Comando_Rele_Falla_OFF; break;
	   case CMD_RELE_ALARMA_ON: //return Comando_Rele_Alarma_ON; break;
	   case CMD_RELE_ALARMA_OFF://return Comando_Rele_Alarma_OFF;break; 
	   case CMD_RELE_LOCK_ON:   //return Comando_Rele_Lock_ON;   break;
	   case CMD_RELE_LOCK_OFF:  //return Comando_Rele_Lock_OFF;  break; 
	   case CMD_RELE_REJECT_CONFIG:// return Comando_Rele_Reject_Conf;  break;
	   case CMD_RELE_ALARMA_FLASH: // return Commando_Rele_Alarm_Flash; break;
	   case CMD_RELE_LOCK_FLASH:   // return Commando_Rele_Lock_Flash;  break;
	   case CMD_RELE_FALLA__FLASH://return Commando_Rele_Falla_Flash; break;
	   case CMD_TX_ACK_UPIO: return Commando_TX_ACK_UPIO;break;
                                  break;
	   default: return 0;} 
}//fin Buqueda_de_Comandos_RX------------------------------


/*    3   3-> 1   2   3
 *    3h  3h 14h 13h  2h
 *   STX,LEN,CMD,CRC,ETX 
 *   para c. indica que posicion de byte parametro es
 *   d: es el byte del parametro valor
 *    version 070422-1201*/
unsigned char Commando_TX_ACK_UPIO(unsigned char c,unsigned char d,unsigned short int s){
	s=0; 
	switch(c){
	   case 2:if(d==CMD_TX_ACK_UPIO_CRC){
		                serial.vars.var.ncountNopeAns=0;//hay respuesta
		                //serial.vars.Flags.bitF.ledComunicaciones=0;
		                e.ERROR.bits.aLed4_Comm_Warnning_Sys=0;
	                 return TRUE;}//COMAndo ejecutado just fine
	          else return FALSE;         
		      break;
	   case 1:return TRUE;
	   default:break;}
}//fin Comando_Rele_Falla_ON---------------------------------


/*se interrupe cada segundo*/
void IRQ_comunicacion_IOUP(void){
//static unsigned char ncount1;	
//const unsigned char TIEMPO_MONITOR=5;//TIEMPO para declarar no comunicaciones
       
//      if(ncount1++>TIEMPO_MONITOR){
//    	   ncount1=0;
//    	   serial.vars.Flags.bitF.ledComunicaciones=ERROR_RECEPCION_ACK_IO;}
//      
	
}//fin IRQ_comunicacion_IOUP------------------------------------



/*Transmision de acknowledge hacia la IO la IO manda el akw
 * y en la UP  se pone la bandera en cero y vuelve a mandar el Ack
 *  si no recive ack, un led es mas lento
 *   verison 280322-1520 */
void Transmission_Acknowledge(void){
	 

	    serial.tx.appendByte(STX,&serial.tx);
	    serial.tx.appendByte(0x03,&serial.tx);
	    serial.tx.appendByte(CMD_TX_ACK_UPIO,&serial.tx);
	    serial.tx.appendByte(CMD_TX_ACK_UPIO_CRC,&serial.tx);
	    serial.tx.appendByte(ETX,&serial.tx);
	
}//fin Transmission_Acknowledge-------------------------------


void vtask11_Transmision_General_hacia_la_IO(void){
	vTask1_Transmision_al_CPU_TFT();
	vTask3_ImAlive_Transm_al_CPU_TFT();
	vTask2_ADC_to_FIFO_tx_CPU_TFT();
	vTask10_Comando_Deteccion_Prod();
	vTask16_ErrorBAlance_Transm_al_CPU_TFT();
	vTask17_Error_Offset_Unset_Transm_al_CPU_TFT();
    vTask18_Error_Driver_OFF_Transm_al_CPU_TFT();

}//fin vtask11_Transmision_General_hacia_la_IO---------



