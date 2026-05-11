/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * This notice applies to any and all portions of this file
  * that are not between comment pairs USER CODE BEGIN and
  * USER CODE END. Other portions of this file, whether 
  * inserted by the user or by software development tools
  * are owned by their respective copyright owners.
  *
  * Copyright (c) 2020 STMicroelectronics International N.V. 
  * All rights reserved.
  *
  * Redistribution and use in source and binary forms, with or without 
  * modification, are permitted, provided that the following conditions are met:
  *
  * 1. Redistribution of source code must retain the above copyright notice, 
  *    this list of conditions and the following disclaimer.
  * 2. Redistributions in binary form must reproduce the above copyright notice,
  *    this list of conditions and the following disclaimer in the documentation
  *    and/or other materials provided with the distribution.
  * 3. Neither the name of STMicroelectronics nor the names of other 
  *    contributors to this software may be used to endorse or promote products 
  *    derived from this software without specific written permission.
  * 4. This software, including modifications and/or derivative works of this 
  *    software, must execute solely and exclusively on microcontroller or
  *    microprocessor devices manufactured by or for STMicroelectronics.
  * 5. Redistribution and use of this software other than as permitted under 
  *    this license is void and will automatically terminate your rights under 
  *    this license. 
  *
  * THIS SOFTWARE IS PROVIDED BY STMICROELECTRONICS AND CONTRIBUTORS "AS IS" 
  * AND ANY EXPRESS, IMPLIED OR STATUTORY WARRANTIES, INCLUDING, BUT NOT 
  * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR A 
  * PARTICULAR PURPOSE AND NON-INFRINGEMENT OF THIRD PARTY INTELLECTUAL PROPERTY
  * RIGHTS ARE DISCLAIMED TO THE FULLEST EXTENT PERMITTED BY LAW. IN NO EVENT 
  * SHALL STMICROELECTRONICS OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
  * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
  * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, 
  * OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF 
  * LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING 
  * NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
  * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dac.h"
#include "dma.h"
#include "fatfs.h"
#include "i2c.h"
#include "iwdg.h"
#include "rtc.h"
#include "sdio.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include <stdarg.h> //for va_list var arg functions
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
//TIM_HandleTypeDef htim14 ;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
//*************************************************************************************************************
//   OPTION 1 :  設備選用 3 選 一
//*************************************************************************************************************
// OPTION @ main.h 
//define PL270 
//*************************************************************************************************************
//   OPTION 2 :  BLE 模組初始化選項 ( 選一個 或 不選 )
//*************************************************************************************************************
//#define E104_BT05_init   // --> initial E104_BT05 module use 0xfff0 0xfff1 0xfff2(E104_BT05_uuid)uuid
//#define BLE_SPP          // --> initial BLE_SPP(TLS03) module use		0xfee0 0xfee1 0xfee2 uuid					     											  
//#define WLT8266BM        // --> initial WLT8266BM module use	0xfff0 0xfff1 0xfff2 uuid & device name = E104-BT05 
//*************************************************************************************************************

//*************************************************************************************************************
//*************************************************************************************************************
#define CH_0 0x00 // dim-1 mode
#define CH_1 0x01 // 1-ch mode 
#define CH_2 0x02 // 2-ch mode
#define CH_3 0x03 // 3-ch mode
#define CH_4 0x04 // 4-ch mode 
#define CH_5 0x05 // 5-ch mode // for ww+w color dimmer use only






#define PIXEL 0x00
#define Double_CH 0x02
#define CHANNEL 0x01
//#define CH_4 0x03

//#define PIXEL   //( 適合全彩控制 )  ( P1,P2,P3,P4 輸出相同  )
   // CT-DX24/DX21 
	 //  001 ~ 680 單點全亮色輸出
	 //  9001 ~ 9255 所有點位準輸出/each port( 9001 : PWM = 1 , 9002 : PWM = 2  , .... 9255 : PWM = 255 ) 
 
   // CT-DP24/DP21 : 
	 //  0001 ~ 4096 單點全亮輸出
	 //  9001 ~ 9255 所有點位準輸出/each port( 9001 : PWM = 1 , 9002 : PWM = 2  , .... 9255 : PWM = 255 ) 
	 
//#define Double_CH //( 適合雙單色控制 )( P1,P2,P3,P4 輸出相同 )
   // CT-DX24/DX21 
	 //  0001 ~ 1024 單點全亮輸出
	 //  9001 ~ 9255 所有點位準輸出/each port( 9001 : PWM = 1 , 9002 : PWM = 2  , .... 9255 : PWM = 255 ) 
 
   // CT-DP24/DP21 : 
	 //  0001 ~ 6144 單通道全亮輸出
	 //  9001 ~ 9255 所有點位準輸出/each port( 9001 : PWM = 1 , 9002 : PWM = 2  , .... 9255 : PWM = 255 ) 
								
				
//#define CHANNEL //( 適合單色控制 )( P1,P2,P3,P4 輸出相同  )
   // CT-DX24/DX21 
	 //  001 ~ 2048 單通道全亮輸出
	 //  9001 ~ 9255 所有點位準輸出/each port( 9001 : PWM = 1 , 9002 : PWM = 2  , .... 9255 : PWM = 255 ) 
 
   // CT-DP24/DP21 : 
	 //  0001 ~ 12288 單通道全亮輸出/each port	
	 //  9001 ~ 9255 所有點位準輸出/each port( 9001 : PWM = 1 , 9002 : PWM = 2  , .... 9255 : PWM = 255 )
#ifdef CT_DX24B  //#ifdef DMX512
  #define port_ch_ptr_NUM	 510	     // (170 pixels x3) = 510 channels/port, (XX 511 ,512 為 輸出為 0)
	#define ch_ptr_NUM   		 2040  + 1	     // 2040 ch = (170 x 3) ch/port x 4 port	  
	#define ch_cnt_NUM       513 		 //	512 chxels/port + 1
	#define live_pixel_NUM   680 		 //	170x4 
#endif

#ifdef CT_DX224B  //#ifdef DMXP	 
	#define port_ch_ptr_NUM	 3072 + 1	     // (1024 pixels x3) = 3072 channels/port , 511 ,512 為 輸出為 0
	#define ch_ptr_NUM   	   12288+ 4 	     // 12288 ch = (1024 x 3)ch/port x 4 port
	#define pixel_cnt_NUM    1025	     // 1024 pixels/port + 1
	#define live_pixel_NUM   4096 		 //	1024x4 
#endif

// SD card 相關
#define  SD_RDBYTE_MAX					 512 //1024	 // 一次讀SD card資料最大值,實際回應的資料由rd回傳得到!

// 此大小建議 heap 改成 0x800 ( 2k ) 比較好


// 定義最大有效畫面
//#define  pic_MAXNUM             		  11000  //  設定有幾個畫面要執行 ( seg000.noo 有幾個畫面 )

// sd card 有效資料的開頭
#define  file_data_base            	      0x100  //  檔案資料的開頭位址
 
// mode 定義
#define  MASTER	  0          					// mode
#define  SLAVER   1			 					// mode

// 進入/  離開 live mode all led flash 次數
#define FLASH_1  1
#define FLASH_2  2

// 控制器的播放段數
#define  dmx_play_speed_level			  11
// T0的中斷周期
#define  T0_NUM             			      16  //  T0 中斷的時間為 1/30sec 除以 T0_num
// master mode 定時傳送間隔時間
#define  regular_NUM						  30  //  1/30 sec 一次計數	, 定時更新的時間 ( 1 sec 傳送新的更新命令(set M_3sectx_flag= 1),
												  //  要配合pic_req_flag = 1 ,一起才更新檔案指標

#define  uart_detect_NUM 					  300  // 33.33ms x 300 = 10 sec ( 10 sec  uart control timeout check )

#define  digital_check_NUM  2  // digital read 相同的次數

// 定義uart1 接收緩沖區(同步通信)
#define   RX_MAX 20						   // 20 byte	uart1 
#define   RX2_MAX 12						   // 7 byte	uart2

//define  i2c eeprom 24lc512 
#define ADDR_24LC512_Write 0xA0
#define ADDR_24LC512_Read 0xA1
#define EE_BufSize 0x80 // 1 page size used( 128 byte )

#define   BLECMD_CNT 3  //  2 sec one time total is 6 sec 
#define   UICMD_CNT 5   //  2 sec one time total is 10 sec 



/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint8_t buffer[4096];          //  sd card read buffer ( for  *.noo used )
static uint8_t buffer1[16];           //  sd card read buffer1 ( for *.fpp read used )


uint8_t EE_WriteBuf[EE_BufSize],EE_ReadBuf[EE_BufSize];
uint8_t ColdStart_H ;
uint8_t ColdStart_L ;
uint16_t i;

RTC_TimeTypeDef 		s_time ;
RTC_DateTypeDef 		s_date ;
extern DMA_HandleTypeDef hdma_sdio;
extern SD_HandleTypeDef hsd;
extern TIM_HandleTypeDef htim12;
extern TIM_HandleTypeDef htim13;
extern TIM_HandleTypeDef htim14;

extern DMA_HandleTypeDef hdma_uart7_tx;
extern DMA_HandleTypeDef hdma_uart4_rx;

extern DMA_HandleTypeDef hdma_usart1_tx;
extern DMA_HandleTypeDef hdma_usart2_tx;
extern DMA_HandleTypeDef hdma_usart6_rx;
extern UART_HandleTypeDef huart4;
extern UART_HandleTypeDef huart7;
extern UART_HandleTypeDef huart8;
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart6;




FATFS card1 ; //SDFatFs;  /* File system object for SD card logical drive */		   
static FIL file0 ;  // file from seg000~ seg099.acc or seg000~ seg099.noo 
static FIL file1 ;  // file from seg000~ seg099.FPP 

static DIR master_id00 ;
//char SDPath[4]; /* SD card logical drive path */
//static uint8_t buffer[_MAX_SS]; /* a work buffer for the f_mkfs() */
static unsigned char ch_mode = 0xff ;  // 預先設定一個最大值
static unsigned char ch_mode_temp = 0  ;
static unsigned char ch_mode_temp1[3]  ;
static unsigned char ch_mode_debug   ;
static unsigned char ch_mode_temp1_cnt = 0x00  ;


FRESULT res;  
FRESULT fresult;					 //  sd card fatfs 讀取回應狀態???
                                                          /* FatFs function common result code */
//uint32_t byteswritten, bytesread;                     /* File write/read counts */
//uint8_t wtext[] = "This is STM32 working with FatFs"; /* File write buffer */
//uint8_t rtext[100];                                   /* File read buffer */
	
// 系統宣告用RAM

//volatile unsigned char dmx_buffer[ch_ptr_NUM+1] ; // system 播放的緩沖區,與pixel_cnt一起使用
static unsigned char dmx_buffer[12288+5] ; // system 播放的緩沖區,與pixel_cnt一起使用
static unsigned char zero[12288+5]  ;
static unsigned char allon[12288+5]  ;
static unsigned char DMX[5] ;

/*  24 dmx 顯示區資料分布 
 p 1~6   :  0    ~ 3072   ( 第一個 byte 為 slot 0 , 其他為  ch1 ~ ch 3072 資料 ) 
 p 7~12  : 3073  ~ 6145   ( 第一個 byte 為 slot 0 , 其他為  ch1 ~ ch 3072 資料 )
 p 13~18 : 6146  ~ 9218   ( 第一個 byte 為 slot 0 , 其他為  ch1 ~ ch 3072 資料 )
 p 19~24 : 9219  ~ 12291  ( 第一個 byte 為 slot 0 , 其他為  ch1 ~ ch 3072 資料 )
*/

/*  4 dmx 顯示區資料分布 
 p 1   :  0    ~ 512    ( 第一個 byte 為 slot 0 , 其他為  ch1 ~ ch 512 資料 ) 
 p 2   : 3073  ~ 3585   ( 第一個 byte 為 slot 0 , 其他為  ch1 ~ ch 512 資料 )
 p 3   : 6146  ~ 6658   ( 第一個 byte 為 slot 0 , 其他為  ch1 ~ ch 512 資料 )
 p 4   : 9219  ~ 9731   ( 第一個 byte 為 slot 0 , 其他為  ch1 ~ ch 512 資料 )
*/


unsigned char debug_option = 0x00 ; //  ( bit0 & bit1 )
unsigned long ch_cnt ;               // DMX通道計數器(for T0,T1 周期)
unsigned long pixel_cnt = 0   ;		 // 播放點數(pixel)計數器
unsigned int  play_cnt = 0x00 ;      // 播放畫面計數器( T0 中斷時間的倍數 )
unsigned int  dmx_timer_cnt = 0x00  ;// DMX 信號產生計數器( T0 中斷時間的倍數 )     
unsigned int regular_tx_cnt = 0x00 ;// 定時間傳送同步通信訊息計數器
unsigned int uart_detect_cnt = 0x00 ; // uart control timeout check counter 

unsigned long pic_cnt = 0x00 ;       // sd card 畫面計數器,	  ( 由1 ~N 個畫面 )
unsigned long pic_cnt_temp ;		 // sd card 畫面計數器緩沖器
unsigned char pic_state  ;		     // sd card 檔案讀取畫面的狀態 ( = 0 等待執行解碼 , = 1 可以執行解碼 ,=2 讀新檔 ,=3 讀新指標)
unsigned char pic_state_next =0x00 ; // pic_state 的緩沖變數

unsigned int  onesec_cnt = 0x00 ;

// 轉輪開關相關
unsigned int  temp 				   ; //  轉輪開關讀取的緩沖暫存器
unsigned int  sw_cnt =0x00		   ; //  轉輪開關讀取的緩沖暫存器
unsigned char d_1_temp ;
unsigned char d_1 ;
unsigned char d_10 ;
unsigned char d_100 ;
unsigned char d_1000 ;

unsigned int  current_speed = 0x00 ; //  轉輪開關的速度參數 ( 0 ~ 9 )
unsigned char bright_data =0x07 ;	 //  轉輪開關的亮度參數 ( 0 ~ 7 ) , ( 8,9 強制設定為 7 ) 可適用於 DMXP & DMX512 協定
unsigned char pgm_cnt = 100 ;		 //  轉輪開關的檔案參數 ( 0 ~ 99 )
unsigned char file_cnt = 100 ;		 //  轉輪開關檔的緩沖變數
unsigned char file_busy = 0x00 ;	 //  開關檔案切換旗標( 開新檔中不准許切換開關 ) 
// sd card 解碼
unsigned char sdcard_mode  ;  				 //  模式選擇 master mode = 0   , slave mode = 1 
unsigned char mode  ;  				 //  模式選擇 master mode = 0   , slave mode = 1 
unsigned char sd_error_flag = 0x000; //  sd cacd 讀取錯誤旗標 
//__align(16) unsigned char buffer[5000];          //  sd card read buffer ( for  *.noo used )
//__align(16) unsigned char buffer1[10];           //  sd card read buffer1 ( for *.fpp read used )

unsigned int  i_ptr ; 					 //  sd card 一次讀緩沖區的數據指標變數  
unsigned int  i_max ;				 //  sd card 一次讀緩沖區的數據指標變數最大數
unsigned int  ch_ptr ;               //  檔案資料的4 port pixel變數 ( 0 ~ 12287 )最大12288 /( 0 ~ 2039 )最大2040  個 byte data 
unsigned char len ;                  //  sd card 檔案連續的資料長度( SD 解碼RLE壓縮時用 ) 
unsigned int  rd;					   //  sd card 讀取緩充區回覆時際讀取的大小 ( for *.acc or *.noo used )
unsigned int  rd1;					 //  sd card 讀取緩充區回覆時際讀取的大小 ( for *.fpp read used )
//unsigned int  bw;					 //  sd card 寫入緩充區回覆時際讀取的大小 ( for *.fpp read used )

unsigned long f_ptr ;                //  每一個畫面的檔案指標位址變數 
unsigned long pic_max ;              //  *.fpp 檔案的最大畫面數 

// add sd decode
unsigned char no_readsdcmd = 0 ; // flag
unsigned char empty_pic = 0 ; // flag
unsigned long  empty1  ;
unsigned long  empty2  ;
unsigned char empty_offset = 0 ;

// 解碼相關旗標
unsigned char ss_id_cnt  ;           //  slaver id number 
unsigned char file_int_flag  ;       //  檔案更新中斷旗標
unsigned char pic_req_flag  ;        //  新畫面讀取需求的旗標
unsigned char pic_finish ;           //  解碼完成一個pic處理的旗標
unsigned char file_finish ;          //  解碼完成一個file處理的旗標
unsigned char M_tx_flag = 0x00 ;	 //  (TX)立即傳送同步通信訊息旗標 
unsigned char M_3sectx_flag = 0x00 ; //	 (TX)定時間傳送同步通信訊息旗標
unsigned char S_fast_flag = 0 ;	     //  slaver mode 快速變更旗標
unsigned char S_regular_flag = 0 ;	 //  slaver mode 定期校正旗標
unsigned char S_flag = 0 ;	         //  slaver mode 更新旗標

unsigned char M_sw_flag ;			 // Slaver 機 接收masert sw 更新,flag 設定成 1( 有 uart1 rx )
unsigned char U_sw_flag ;			 // Master 機 有uart sw 傳來時, flag 設定成 1
//-------------------------------------------------------------------
unsigned char live_state  ;	     //  
unsigned char next_live_state = 0 ;	 //  
unsigned char live_enable = 0 ;	     //  
unsigned char live_disable = 0 ;	 //  
unsigned char live_pixel_enable = 0 ;//  
unsigned char live_pixel_disable = 0 ;//  
unsigned char all_toggle_flag = 0 ;	//  
//unsigned char odd_toggle_flag = 0 ;	//  
unsigned char one_sec_cnt  ;		//  
unsigned char flash_cnt = 0x00  ;		//  
unsigned char digital ;		//  

unsigned int live_pixel ;		//  
//unsigned int live_channel ;		//  

// uart1同步接收相關 
unsigned char rx_file =100 ;	     //  接收模式下收到的file變數值
unsigned int  rx_speed = 0x00  ;	 //	 接收模式下收到的speed變數值
unsigned char rx_bright= 0x00  ;	 //  接收模式下收到的bright變數值
unsigned int  rx_pic = 0x0000  ;	 //  接收模式下收到的pic變數值(預設一定為pgm=0,否則不會有傳送和接收的動作)  
char uart1_RxBuf[1 + RX_MAX];	     //  uart1 接收緩沖區
unsigned char BufP = 0;				 //  uart1 接收緩沖區變數

// uart2同步接收相關 
unsigned char uart2_RxBuf[1 + RX2_MAX];	     //  uart2 接收緩沖區
unsigned char uart2_data[9];	             //  uart2 接收緩沖區
unsigned char e =0 ;							 // pointer

unsigned char BufP2 = 0;				 //  uart1 接收緩沖區變數
unsigned char ui_control_mode = 1 ;   // set default is BLE mode
unsigned char U_fileH ;
unsigned char U_fileL ;
unsigned int  U_file ;

unsigned char U_file_check_cnt =0x00  ;
unsigned char U_file_temp[3] ;		     //  讀 3 次相同 U_file 才會切換 

unsigned char U_speed ;
unsigned char U_bright ;
unsigned char U_debug = 0 ; //  0 : not debug mode , 1 : is debug mode  2016/11/22 add

//unsigned char digital_check_cnt =0x00  ;
//unsigned char digital_temp[digital_check_NUM] ;		     //  讀 2 次相同sw 才會切換


int live_offset ;

static char  s_var[22] ;
static char  s_var1[22] ;
static char  s_var2[22] ;
static char  ss_id[22] ;		
static char  ss_ch[25] ;  // new
static char  s_temp[25] ;



uint8_t ch;	

uint8_t u1_callback_flag = 0  ;
uint8_t u2_callback_flag = 0  ;
uint8_t u3_callback_flag = 0  ;
uint8_t u7_callback_flag = 0  ;
uint8_t shutdown_flag = 0 ;

//===for uart4 BLE ==============================================
// uart1 tx buffer 
uint8_t tx_buf[40] ;
// DMA receive buffer  
//#define RX_LEN        64

typedef struct  
{  
uint8_t  RX_flag:1;        //IDLE receive flag
uint16_t RX_Size;          //receive length
uint8_t  RX_pData[64]; //DMA receive buffer
}USART_RECEIVETYPE;  

USART_RECEIVETYPE     UsartType1;

// uart rx  ring buffer  
#define UART_BUFFER_SIZE    256
static uint8_t UART_Buffer[UART_BUFFER_SIZE];

static size_t ulen, tocopy = 0x00 ;
static size_t Write = 0x00 ;  // 16bit unsigned int
static size_t Write_ptr  ;    // 16bit unsigned int
static size_t Read = 0x00 ;   // 16bit unsigned int
// cmd buffer 
static uint8_t cmd[64];
static size_t cmd_len ; // 16bit unsigned int
uint8_t cmd_len_temp ; 

//===for uart6 ==============================================
uint8_t tx2_buf[40] ;
// DMA receive buffer  
#define RX2_LEN    20 

typedef struct  
{  
uint8_t  RX2_flag:1;        //IDLE receive flag
uint16_t RX2_Size;          //receive length
uint8_t  RX2_pData[64]; //DMA receive buffer
}USART_RECEIVETYPE2;  

USART_RECEIVETYPE2     UsartType2;

// uart rx  ring buffer  
#define UART6_BUFFER_SIZE    256
static uint8_t UART6_Buffer[UART6_BUFFER_SIZE];
static size_t ulen2, tocopy2 = 0x00 ;
static size_t Write2 = 0x00 ;  // 16bit unsigned int
static size_t Write2_ptr  ;    // 16bit unsigned int
static size_t Read2 = 0x00 ;   // 16bit unsigned int
// cmd buffer 
static uint8_t cmd2[64];
static size_t cmd2_len ; // 16bit unsigned int
uint8_t cmd_len2_temp ;


//uint8_t* ptr;
//uint8_t* r_ptr; // for uart rx buffer read ptr
//uint8_t* w_ptr; // for uart rx buffer write ptr
// AutoPlay_TYPE  ,time is same as RTC use BCD format !
#define Toatl_set_number    3
typedef struct  
{  
uint8_t  onmonth ;      
uint8_t  ondate ;	
uint8_t  offmonth ;
uint8_t  offdate ;	
uint8_t  onhour ;        
uint8_t  onminute ;          
uint8_t  offhour ; 
uint8_t  offminute ;	
uint8_t  pgm ;          // till now ( 0~9 ,0x10 ,0x11 )
uint8_t  speed ; 	      // max = 9 (0~9)
uint8_t  brightness ; 	// max = 7 (0~7)
uint16_t r_pwm ;
uint16_t g_pwm ;	
uint16_t b_pwm ;
uint16_t w_pwm ;	
}AutoPlay_TYPE;  

AutoPlay_TYPE   Auto[Toatl_set_number]; // Auto[1] : is normal ,Auto[2] : is holiday  

//uint8_t  specialday_flag = 0x00  ;
uint8_t  program  ;            // ble manual mode program ( range 00 ~ 98 ) 
uint8_t  next_program = 0x00 ;
uint8_t  brightness = 0x07  ;  // ble manual mode brightness ( range 0-7 )
uint8_t  next_brightness = 0x07 ;
uint8_t  speed = 9 ;          // ble manual mode speed  ( range 0-9 ) 
uint8_t  next_speed = 9 ;
uint8_t  mode = 0x00 ;  // 00 : menu mode 01: auto program
uint8_t  manual_flag = 1 ;   // ble 手動模式開啟

uint8_t  normalday_sw = 0 ;  // 平日設定輸出開關
uint8_t  holiday_sw = 0 ;    // 假日設定輸出開關
uint8_t  normalday_flag = 0 ;  // 平日設定輸出時段狀態
uint8_t  holiday_flag = 0 ;  // 假日設定輸出時段狀態

uint8_t  color_state = 0x00 ; 
uint8_t  color_flag = 0x00 ; 
uint8_t  next_color_flag = 0x00 ;
uint8_t  sec1_flag = 0x00 ;
uint8_t  output_enable = 1 ;
uint8_t  autooutput_trig = 0 ; 
uint8_t  trig_test = 0 ;
uint16_t temp_min1 ; // now time
uint16_t temp_min2 ; // auto[2]. on time
uint16_t temp_min3 ; // auto[2]. off time
uint16_t temp_min4 ; // auto[1]. on time
uint16_t temp_min5 ; // auto[1[. off time


uint8_t temp_date ; // now date
uint8_t temp_month ; // start date

// now pwm value
uint16_t now_r_pwm = 0x00 ; // 最後輸出 r pwm值
uint16_t now_g_pwm = 0x00 ; // 最後輸出 g pwm值
uint16_t now_b_pwm = 0x00 ; // 最後輸出 b pwm值
uint16_t now_w_pwm = 0x00 ; // 最後輸出 w pwm值
uint8_t r_pwm_le_flag = 0x00 ; // 比較值 > flag
uint8_t r_pwm_ge_flag = 0x00 ; // 比較值 < flag
uint8_t g_pwm_le_flag = 0x00 ; // 比較值 > flag
uint8_t g_pwm_ge_flag = 0x00 ; // 比較值 < flag
uint8_t b_pwm_le_flag = 0x00 ; // 比較值 > flag
uint8_t b_pwm_ge_flag = 0x00 ; // 比較值 < flag 
uint8_t w_pwm_le_flag = 0x00 ; // 比較值 > flag
uint8_t w_pwm_ge_flag = 0x00 ; // 比較值 < flag

//uint16_t now_i_pwm = 255 ; 	// 電量顯示值

// color ring 或 靜態程式的暫態值 
uint16_t next_r_pwm ; //
uint16_t next_g_pwm ; 
uint16_t next_b_pwm ;
uint16_t next_w_pwm ;

// color ring 
uint16_t p08_r_pwm  ; // 最後輸出 r pwm值
uint16_t p08_g_pwm  ; // 最後輸出 g pwm值
uint16_t p08_b_pwm  ; // 最後輸出 b pwm值
uint16_t p08_w_pwm  ; // 最後輸出 w pwm值


// target pwm value 
uint16_t new_r_pwm = 0x00 ;
uint16_t new_g_pwm = 0x00 ;
uint16_t new_b_pwm = 0x00 ;
uint16_t new_w_pwm = 0x00 ;
uint16_t new_i_pwm = 0x00 ;

uint8_t identify = 0x00 ;
uint8_t id_cnt = 0x00 ;
uint8_t pwr_flag = 0x00 ; // display pwr use! 顯示電力使用
uint8_t pwr_cnt = 0x00 ; // display pwr use!
uint8_t factory_flag = 0x00 ;
uint8_t auto_edit_flag = 0x00 ;
uint8_t debug_flag = 0x00 ;
uint8_t debug_state = 0x00 ;
//uint16_t pgm7[4] ; // r,g,b,w ( color ball picker )
uint8_t ok_flag = 0x00 ;
uint8_t toggle_ledbit = 0x00 ;
uint8_t step2 = 0x00 ;
uint8_t cnt_80 ; 
uint8_t device_pw[4] ; 
uint8_t pgm_page_cnt = 9 ; // from 1~ 9 max = 9 
uint16_t warm_code ;
uint8_t ble_rename_flag = 0 ;
uint8_t ble_cnt = BLECMD_CNT ; // when have ble_cmd coming set max value
uint8_t ui_cnt = UICMD_CNT ; // when have ble_cmd coming set max value ,作用當沒有ble cmd 6 秒後判斷要不要寫入 eeprom

uint8_t static_dim_flag ;

uint8_t error_cmd = 0x00 ;
uint8_t error_cmd2 = 0x00 ; 
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
/* Private user code ---------------------------------------------------------*/

//rom table 
const unsigned int tabel_10v[256] =
{0,
// 0.333v~3.3v ( 1v ~ 10v )
414,428,443,457,472,486,501,515,530,544,559,573,588,602,617,631,646,660,675,689,704,718,733,747,762,776,791,805,820,834,849,863,878,892,907,921,936,950,965,979,994,1008,1023,1037,1052,1066,1081,1095,1110,1124,1139,1153,1168,1182,1197,1211,1226,1240,1255,1269,1284,1298,1313,1327,1341,1356,1370,1385,1399,1414,1428,1443,1457,1472,1486,1501,1515,1530,1544,1559,1573,1588,1602,1617,1631,1646,1660,1675,1689,1704,1718,1733,1747,1762,1776,1791,1805,1820,1834,1849,1863,1878,1892,1907,1921,1936,1950,1965,1979,1994,2008,2023,2037,2052,2066,2081,2095,2110,2124,2139,2153,2168,2182,2197,2211,2226,2240,2255,2269,2283,2298,2312,2327,2341,2356,2370,2385,2399,2414,2428,2443,2457,2472,2486,2501,2515,2530,2544,2559,2573,2588,2602,2617,2631,2646,2660,2675,2689,2704,2718,2733,2747,2762,2776,2791,2805,2820,2834,2849,2863,2878,2892,2907,2921,2936,2950,2965,2979,2994,3008,3023,3037,3052,3066,3081,3095,3110,3124,3139,3153,3168,3182,3196,3211,3225,3240,3254,3269,3283,3298,3312,3327,3341,3356,3370,3385,3399,3414,3428,3443,3457,3472,3486,3501,3515,3530,3544,3559,3573,3588,3602,3617,3631,3646,3660,3675,3689,3704,3718,3733,3747,3762,3776,3791,3805,3820,3834,3849,3863,3878,3892,3907,3921,3936,3950,3965,3979,3994,4008,4023,4037,4052,4066,4081,4095		
};

const unsigned int tabel_10v_1[8][256] =
{
	{ // brightness = 0 (L1)  ( 0.333v~3.3v ) ( 1v ~ 3.5v )
//		0,414,418,422,426,430,434,438,442,446,450,454,458,462,466,470,474,478,482,486,490,494,498,502,506,510,514,518,522,526,530,534,538,542,546,550,554,558,562,566,570,574,578,582,587,591,595,599,603,607,611,615,619,623,627,631,635,639,643,647,651,655,659,663,667,671,675,679,683,687,691,695,699,703,707,711,715,719,723,727,731,735,739,743,747,751,755,759,763,767,771,775,779,783,787,791,795,799,803,807,811,815,819,823,827,831,835,839,843,847,851,855,859,863,867,871,875,879,883,887,891,895,899,903,907,911,915,919,924,928,932,936,940,944,948,952,956,960,964,968,972,976,980,984,988,992,996,1000,1004,1008,1012,1016,1020,1024,1028,1032,1036,1040,1044,1048,1052,1056,1060,1064,1068,1072,1076,1080,1084,1088,1092,1096,1100,1104,1108,1112,1116,1120,1124,1128,1132,1136,1140,1144,1148,1152,1156,1160,1164,1168,1172,1176,1180,1184,1188,1192,1196,1200,1204,1208,1212,1216,1220,1224,1228,1232,1236,1240,1244,1248,1252,1256,1260,1265,1269,1273,1277,1281,1285,1289,1293,1297,1301,1305,1309,1313,1317,1321,1325,1329,1333,1337,1341,1345,1349,1353,1357,1361,1365,1369,1373,1377,1381,1385,1389,1393,1397,1401,1405,1409,1413,1417,1421,1425,1429,1433		
// gama 3
      0,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,415,415,415,415,415,415,415,415,415,416,416,416,416,416,416,417,417,417,417,418,418,418,419,419,419,420,420,421,421,421,422,422,423,423,424,425,425,426,426,427,428,428,429,430,431,431,432,433,434,435,436,436,437,438,439,440,442,443,444,445,446,447,449,450,451,452,454,455,457,458,460,461,463,464,466,468,469,471,473,475,476,478,480,482,484,486,488,490,493,495,497,499,502,504,506,509,511,514,516,519,522,524,527,530,533,536,539,542,545,548,552,555,558,561,565,568,571,575,578,582,586,589,593,597,601,604,608,612,616,621,625,629,633,638,642,646,651,655,660,665,670,674,679,684,689,694,699,704,710,715,720,726,731,737,742,748,754,759,765,771,777,783,789,796,802,808,815,821,828,834,841,848,855,861,868,875,883,890,897,904,912,919,927,934,942,950,958,966,974,982,990,998,1008,1017,1025,1034,1043,1051,1060,1069,1078,1087,1096,1105,1115,1124,1134,1143,1153,1162,1172,1182,1192,1202,1212,1223,1233,1243,1254,1264,1275,1286,1297,1308,1319,1330,1341,1352,1364,1375,1387,1398,1410,1433		
	},
	
	{ // brightness = 1 (L2) ( 0.333v~3.3v ) ( 1v ~ 4v )
//		0,414,419,424,428,433,438,443,448,453,457,462,467,472,477,481,486,491,496,501,506,510,515,520,525,530,534,539,544,549,554,559,563,568,573,578,583,587,592,597,602,607,612,616,621,626,631,636,640,645,650,655,660,665,669,674,679,684,689,693,698,703,708,713,718,722,727,732,737,742,747,751,756,761,766,771,775,780,785,790,795,800,804,809,814,819,824,828,833,838,843,848,853,857,862,867,872,877,881,886,891,896,901,906,910,915,920,925,930,934,939,944,949,954,959,963,968,973,978,983,987,992,997,1002,1007,1012,1016,1021,1026,1031,1036,1040,1045,1050,1055,1060,1065,1069,1074,1079,1084,1089,1093,1098,1103,1108,1113,1118,1122,1127,1132,1137,1142,1146,1151,1156,1161,1166,1171,1175,1180,1185,1190,1195,1199,1204,1209,1214,1219,1224,1228,1233,1238,1243,1248,1252,1257,1262,1267,1272,1277,1281,1286,1291,1296,1301,1305,1310,1315,1320,1325,1330,1334,1339,1344,1349,1354,1359,1363,1368,1373,1378,1383,1387,1392,1397,1402,1407,1412,1416,1421,1426,1431,1436,1440,1445,1450,1455,1460,1465,1469,1474,1479,1484,1489,1493,1498,1503,1508,1513,1518,1522,1527,1532,1537,1542,1546,1551,1556,1561,1566,1571,1575,1580,1585,1590,1595,1599,1604,1609,1614,1619,1624,1628,1633,1638	
// gama 3
    0,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,415,415,415,415,415,415,415,415,415,416,416,416,416,416,417,417,417,418,418,418,418,419,419,420,420,420,421,421,422,422,423,423,424,425,425,426,427,427,428,429,429,430,431,432,433,434,435,436,437,438,439,440,441,442,443,445,446,447,448,450,451,453,454,455,457,459,460,462,463,465,467,469,471,472,474,476,478,481,482,485,487,489,491,494,496,498,501,503,506,508,511,514,517,520,522,525,528,531,534,537,540,543,547,550,554,557,560,564,568,571,575,578,582,586,590,594,599,602,606,611,615,620,624,628,633,638,643,648,652,657,662,667,672,676,682,687,693,699,704,709,715,721,727,733,738,744,750,756,763,769,775,781,788,795,802,808,815,822,829,836,844,850,857,865,873,881,887,895,903,911,919,928,935,943,952,960,969,978,985,994,1004,1013,1022,1030,1039,1049,1059,1068,1078,1086,1097,1107,1117,1127,1136,1146,1157,1168,1179,1190,1199,1210,1221,1233,1244,1253,1265,1277,1289,1301,1313,1323,1335,1348,1360,1373,1383,1396,1409,1422,1435,1449,1460,1473,1487,1501,1514,1526,1540,1554,1568,1583,1597,1609,1638		
	},
	
	{ // brightness = 2 (L3)  ( 0.333v~3.3v ) ( 1v ~ 5v )
//		0,414,420,427,433,440,446,453,459,465,472,478,485,491,498,504,510,517,523,530,536,543,549,556,562,568,575,581,588,594,601,607,613,620,626,633,639,646,652,658,665,671,678,684,691,697,703,710,716,723,729,736,742,749,755,761,768,774,781,787,794,800,806,813,819,826,832,839,845,851,858,864,871,877,884,890,896,903,909,916,922,929,935,942,948,954,961,967,974,980,987,993,999,1006,1012,1019,1025,1032,1038,1044,1051,1057,1064,1070,1077,1083,1089,1096,1102,1109,1115,1122,1128,1135,1141,1147,1154,1160,1167,1173,1180,1186,1192,1199,1205,1212,1218,1225,1231,1237,1244,1250,1257,1263,1270,1276,1282,1289,1295,1302,1308,1315,1321,1327,1334,1340,1347,1353,1360,1366,1373,1379,1385,1392,1398,1405,1411,1418,1424,1430,1437,1443,1450,1456,1463,1469,1475,1482,1488,1495,1501,1508,1514,1520,1527,1533,1540,1546,1553,1559,1566,1572,1578,1585,1591,1598,1604,1611,1617,1623,1630,1636,1643,1649,1656,1662,1668,1675,1681,1688,1694,1701,1707,1713,1720,1726,1733,1739,1746,1752,1759,1765,1771,1778,1784,1791,1797,1804,1810,1816,1823,1829,1836,1842,1849,1855,1861,1868,1874,1881,1887,1894,1900,1906,1913,1919,1926,1932,1939,1945,1952,1958,1964,1971,1977,1984,1990,1997,2003,2009,2016,2022,2029,2035,2042,2048
// gama 3
	  0,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,415,415,415,415,415,415,415,416,416,416,416,416,417,417,417,418,418,418,419,419,420,420,420,421,421,422,423,423,424,424,425,426,427,427,428,429,430,431,432,433,434,435,436,437,438,439,440,442,443,444,445,447,448,450,451,453,455,456,458,460,462,463,465,467,469,471,473,476,478,480,482,485,487,489,492,494,497,500,503,505,508,511,514,517,520,524,527,530,533,536,540,543,547,551,555,558,562,566,570,574,578,583,587,591,596,600,605,609,614,619,623,629,633,639,644,649,654,659,665,671,677,682,689,694,700,706,712,719,725,732,738,745,751,758,765,771,779,786,794,801,807,816,823,831,838,847,855,862,871,879,888,896,905,913,921,931,940,949,958,968,977,987,996,1005,1016,1026,1036,1046,1057,1067,1077,1088,1098,1110,1120,1132,1143,1153,1166,1177,1189,1200,1213,1225,1236,1249,1261,1274,1286,1300,1312,1326,1338,1351,1365,1378,1393,1406,1421,1434,1447,1463,1476,1492,1506,1522,1536,1550,1566,1581,1597,1612,1629,1644,1659,1677,1692,1710,1725,1743,1759,1778,1794,1810,1829,1845,1864,1881,1901,1918,1935,1955,1972,1993,2010,2048	
	},
	
	{ // brightness = 3 (L4) ( 0.333v~3.3v ) ( 1v ~ 6v )
//		0,414,422,430,438,446,454,462,470,478,486,494,502,511,519,527,535,543,551,559,567,575,583,591,599,607,615,623,631,639,647,655,663,671,679,687,696,704,712,720,728,736,744,752,760,768,776,784,792,800,808,816,824,832,840,848,856,864,872,881,889,897,905,913,921,929,937,945,953,961,969,977,985,993,1001,1009,1017,1025,1033,1041,1049,1057,1066,1074,1082,1090,1098,1106,1114,1122,1130,1138,1146,1154,1162,1170,1178,1186,1194,1202,1210,1218,1226,1234,1242,1251,1259,1267,1275,1283,1291,1299,1307,1315,1323,1331,1339,1347,1355,1363,1371,1379,1387,1395,1403,1411,1419,1427,1436,1444,1452,1460,1468,1476,1484,1492,1500,1508,1516,1524,1532,1540,1548,1556,1564,1572,1580,1588,1596,1604,1612,1620,1629,1637,1645,1653,1661,1669,1677,1685,1693,1701,1709,1717,1725,1733,1741,1749,1757,1765,1773,1781,1789,1797,1805,1814,1822,1830,1838,1846,1854,1862,1870,1878,1886,1894,1902,1910,1918,1926,1934,1942,1950,1958,1966,1974,1982,1990,1999,2007,2015,2023,2031,2039,2047,2055,2063,2071,2079,2087,2095,2103,2111,2119,2127,2135,2143,2151,2159,2167,2175,2184,2192,2200,2208,2216,2224,2232,2240,2248,2256,2264,2272,2280,2288,2296,2304,2312,2320,2328,2336,2344,2352,2360,2369,2377,2385,2393,2401,2409,2417,2425,2433,2441,2449,2457
// gama 3
     0,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,415,415,415,415,415,415,415,416,416,416,416,416,417,417,417,418,418,419,419,419,420,420,421,421,422,423,423,424,425,425,426,427,428,429,430,431,432,433,434,435,436,437,439,440,441,443,444,445,447,448,450,452,453,455,457,459,461,463,465,467,469,471,473,476,478,481,483,486,488,491,494,496,499,502,505,508,511,515,518,521,525,528,532,535,539,543,546,550,555,559,563,567,572,576,580,585,590,594,599,604,609,614,619,624,630,635,641,646,652,658,664,670,676,682,689,695,702,708,715,721,728,735,742,749,757,764,771,779,787,794,802,810,818,827,835,844,853,862,870,879,888,897,907,916,925,935,945,955,965,975,985,995,1006,1016,1027,1038,1049,1060,1072,1084,1095,1107,1118,1130,1142,1154,1167,1179,1192,1204,1217,1230,1243,1256,1270,1283,1297,1311,1324,1339,1353,1369,1383,1398,1413,1428,1443,1458,1474,1489,1505,1521,1537,1553,1569,1586,1602,1619,1636,1653,1671,1688,1706,1723,1744,1762,1780,1798,1817,1836,1855,1874,1893,1912,1932,1952,1972,1992,2012,2033,2053,2074,2095,2116,2137,2159,2181,2205,2227,2250,2272,2295,2317,2340,2363,2387,2410,2457		
	},
	
	{ // brightness = 4 (L5) ( 0.333v~3.3v ) ( 1v ~ 7v )
//		0,414,424,433,443,453,462,472,482,491,501,511,520,530,540,549,559,569,578,588,597,607,617,626,636,646,655,665,675,684,694,704,713,723,733,742,752,762,771,781,791,800,810,820,829,839,849,858,868,878,887,897,907,916,926,936,945,955,964,974,984,993,1003,1013,1022,1032,1042,1051,1061,1071,1080,1090,1100,1109,1119,1129,1138,1148,1158,1167,1177,1187,1196,1206,1216,1225,1235,1245,1254,1264,1274,1283,1293,1302,1312,1322,1331,1341,1351,1360,1370,1380,1389,1399,1409,1418,1428,1438,1447,1457,1467,1476,1486,1496,1505,1515,1525,1534,1544,1554,1563,1573,1583,1592,1602,1612,1621,1631,1641,1650,1660,1669,1679,1689,1698,1708,1718,1727,1737,1747,1756,1766,1776,1785,1795,1805,1814,1824,1834,1843,1853,1863,1872,1882,1892,1901,1911,1921,1930,1940,1950,1959,1969,1979,1988,1998,2007,2017,2027,2036,2046,2056,2065,2075,2085,2094,2104,2114,2123,2133,2143,2152,2162,2172,2181,2191,2201,2210,2220,2230,2239,2249,2259,2268,2278,2288,2297,2307,2317,2326,2336,2345,2355,2365,2374,2384,2394,2403,2413,2423,2432,2442,2452,2461,2471,2481,2490,2500,2510,2519,2529,2539,2548,2558,2568,2577,2587,2597,2606,2616,2626,2635,2645,2655,2664,2674,2684,2693,2703,2712,2722,2732,2741,2751,2761,2770,2780,2790,2799,2809,2819,2828,2838,2848,2857,2867
// gama 3
	 0,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,415,415,415,415,415,415,415,416,416,416,416,417,417,417,418,418,418,419,419,420,420,421,422,422,423,424,424,425,426,427,428,429,430,431,432,433,434,435,436,438,439,440,442,443,445,446,448,450,452,453,455,457,459,461,463,466,468,470,472,475,477,480,483,485,488,491,494,497,500,503,506,510,513,516,520,523,527,531,535,539,542,547,551,555,560,564,568,573,578,583,588,593,598,603,608,613,619,625,630,636,642,648,654,661,667,673,680,686,693,700,707,714,722,728,736,743,751,759,766,775,783,791,799,808,816,825,834,843,852,862,871,880,890,900,910,920,930,940,951,961,972,983,994,1005,1017,1028,1040,1052,1063,1075,1087,1099,1112,1124,1137,1150,1163,1176,1190,1203,1217,1231,1244,1259,1274,1287,1302,1318,1332,1347,1363,1378,1394,1410,1425,1442,1459,1474,1491,1509,1524,1542,1560,1577,1595,1611,1630,1649,1666,1685,1705,1723,1742,1762,1781,1801,1822,1840,1861,1883,1902,1923,1945,1965,1987,2010,2030,2053,2076,2097,2120,2144,2165,2189,2214,2236,2260,2285,2308,2333,2359,2382,2408,2432,2458,2485,2509,2536,2564,2588,2616,2644,2670,2698,2727,2753,2782,2811,2867	
	},
	
	{ // brightness = 5 (L6) ( 0.333v~3.3v ) ( 1v ~ 8v )
//		0,414,425,437,448,459,470,482,493,504,515,527,538,549,560,572,583,594,606,617,628,639,651,662,673,684,696,707,718,729,741,752,763,775,786,797,808,820,831,842,853,865,876,887,899,910,921,932,944,955,966,977,989,1000,1011,1022,1034,1045,1056,1068,1079,1090,1101,1113,1124,1135,1146,1158,1169,1180,1191,1203,1214,1225,1237,1248,1259,1270,1282,1293,1304,1315,1327,1338,1349,1360,1372,1383,1394,1406,1417,1428,1439,1451,1462,1473,1484,1496,1507,1518,1530,1541,1552,1563,1575,1586,1597,1608,1620,1631,1642,1653,1665,1676,1687,1699,1710,1721,1732,1744,1755,1766,1777,1789,1800,1811,1822,1834,1845,1856,1868,1879,1890,1901,1913,1924,1935,1946,1958,1969,1980,1991,2003,2014,2025,2037,2048,2059,2070,2082,2093,2104,2115,2127,2138,2149,2160,2172,2183,2194,2206,2217,2228,2239,2251,2262,2273,2284,2296,2307,2318,2330,2341,2352,2363,2375,2386,2397,2408,2420,2431,2442,2453,2465,2476,2487,2499,2510,2521,2532,2544,2555,2566,2577,2589,2600,2611,2622,2634,2645,2656,2668,2679,2690,2701,2713,2724,2735,2746,2758,2769,2780,2791,2803,2814,2825,2837,2848,2859,2870,2882,2893,2904,2915,2927,2938,2949,2961,2972,2983,2994,3006,3017,3028,3039,3051,3062,3073,3084,3096,3107,3118,3130,3141,3152,3163,3175,3186,3197,3208,3220,3231,3242,3253,3265,3276
// gama 3
0,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,415,415,415,415,415,415,416,416,416,416,417,417,417,418,418,419,419,420,420,421,422,422,423,424,424,425,426,427,428,429,430,431,432,433,435,436,437,439,440,442,443,445,446,448,450,452,454,456,458,460,462,464,467,469,471,474,477,479,482,485,488,491,494,497,500,504,507,511,514,518,522,525,529,533,537,542,546,550,555,559,564,569,574,579,584,589,594,600,605,611,616,622,629,634,640,647,653,660,666,673,680,687,694,702,709,716,724,732,740,747,755,764,772,781,790,798,807,816,826,835,844,854,864,874,883,893,904,915,925,937,947,958,969,981,992,1004,1016,1028,1040,1052,1064,1078,1091,1103,1117,1130,1143,1157,1172,1185,1199,1213,1229,1243,1257,1273,1288,1303,1319,1335,1351,1367,1383,1400,1417,1433,1450,1468,1485,1502,1521,1539,1557,1575,1595,1613,1632,1650,1671,1690,1710,1729,1751,1771,1791,1813,1834,1854,1875,1898,1920,1941,1963,1987,2009,2032,2055,2080,2103,2126,2152,2175,2199,2224,2250,2275,2300,2325,2352,2378,2404,2432,2458,2485,2512,2541,2568,2596,2623,2654,2682,2710,2739,2770,2799,2829,2861,2891,2921,2951,2985,3015,3046,3078,3112,3144,3176,3209,3276		
	},
	
	{ // brightness = 6 (L7) ( 0.333v~3.3v ) ( 1v ~ 9v )`
//		0,414,427,440,453,466,478,491,504,517,530,543,556,569,581,594,607,620,633,646,659,672,685,697,710,723,736,749,762,775,788,800,813,826,839,852,865,878,891,904,916,929,942,955,968,981,994,1007,1019,1032,1045,1058,1071,1084,1097,1110,1123,1135,1148,1161,1174,1187,1200,1213,1226,1238,1251,1264,1277,1290,1303,1316,1329,1341,1354,1367,1380,1393,1406,1419,1432,1445,1457,1470,1483,1496,1509,1522,1535,1548,1560,1573,1586,1599,1612,1625,1638,1651,1664,1676,1689,1702,1715,1728,1741,1754,1767,1779,1792,1805,1818,1831,1844,1857,1870,1883,1895,1908,1921,1934,1947,1960,1973,1986,1998,2011,2024,2037,2050,2063,2076,2089,2102,2114,2127,2140,2153,2166,2179,2192,2205,2217,2230,2243,2256,2269,2282,2295,2308,2321,2333,2346,2359,2372,2385,2398,2411,2424,2436,2449,2462,2475,2488,2501,2514,2527,2540,2552,2565,2578,2591,2604,2617,2630,2643,2655,2668,2681,2694,2707,2720,2733,2746,2759,2771,2784,2797,2810,2823,2836,2849,2862,2874,2887,2900,2913,2926,2939,2952,2965,2977,2990,3003,3016,3029,3042,3055,3068,3081,3093,3106,3119,3132,3145,3158,3171,3184,3196,3209,3222,3235,3248,3261,3274,3287,3300,3312,3325,3338,3351,3364,3377,3390,3403,3415,3428,3441,3454,3467,3480,3493,3506,3519,3531,3544,3557,3570,3583,3596,3609,3622,3634,3647,3660,3673,3686
// gama 3
	0,414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,415,415,415,415,415,415,416,416,416,416,417,417,418,418,418,419,419,420,421,421,422,423,423,424,425,426,427,428,429,430,431,432,434,435,436,438,439,441,442,444,446,447,449,451,453,455,457,460,462,464,466,469,472,474,477,480,483,486,489,492,495,498,502,505,509,513,517,520,524,528,533,537,541,546,550,555,560,565,570,575,580,586,591,597,602,608,614,620,626,633,639,646,652,659,666,673,680,688,695,703,711,718,726,734,742,751,760,768,777,786,795,804,814,824,833,843,853,864,873,884,895,906,917,928,940,951,962,974,986,998,1011,1023,1036,1049,1062,1075,1088,1102,1116,1130,1144,1159,1173,1187,1202,1217,1232,1248,1264,1280,1296,1312,1328,1344,1361,1378,1396,1413,1431,1449,1466,1484,1503,1522,1541,1560,1580,1599,1619,1638,1658,1679,1700,1721,1742,1763,1785,1805,1828,1850,1873,1895,1919,1942,1965,1987,2012,2036,2060,2085,2110,2135,2161,2187,2211,2237,2264,2290,2317,2345,2372,2400,2426,2454,2483,2512,2541,2570,2600,2630,2660,2688,2719,2750,2781,2813,2845,2877,2909,2939,2972,3006,3039,3073,3107,3141,3176,3211,3244,3279,3315,3351,3388,3424,3461,3499,3533,3571,3610,3686
	},
	
	{ // brightness = 7 (L8) ( 0.333v~3.3v ) ( 1v ~ 10v )
//		0,414,428,443,457,472,486,501,515,530,544,559,573,588,602,617,631,646,660,675,689,704,718,733,747,762,776,791,805,820,834,849,863,878,892,907,921,936,950,965,979,994,1008,1023,1037,1052,1066,1081,1095,1110,1124,1139,1153,1168,1182,1197,1211,1226,1240,1255,1269,1284,1298,1313,1327,1341,1356,1370,1385,1399,1414,1428,1443,1457,1472,1486,1501,1515,1530,1544,1559,1573,1588,1602,1617,1631,1646,1660,1675,1689,1704,1718,1733,1747,1762,1776,1791,1805,1820,1834,1849,1863,1878,1892,1907,1921,1936,1950,1965,1979,1994,2008,2023,2037,2052,2066,2081,2095,2110,2124,2139,2153,2168,2182,2197,2211,2226,2240,2255,2269,2283,2298,2312,2327,2341,2356,2370,2385,2399,2414,2428,2443,2457,2472,2486,2501,2515,2530,2544,2559,2573,2588,2602,2617,2631,2646,2660,2675,2689,2704,2718,2733,2747,2762,2776,2791,2805,2820,2834,2849,2863,2878,2892,2907,2921,2936,2950,2965,2979,2994,3008,3023,3037,3052,3066,3081,3095,3110,3124,3139,3153,3168,3182,3196,3211,3225,3240,3254,3269,3283,3298,3312,3327,3341,3356,3370,3385,3399,3414,3428,3443,3457,3472,3486,3501,3515,3530,3544,3559,3573,3588,3602,3617,3631,3646,3660,3675,3689,3704,3718,3733,3747,3762,3776,3791,3805,3820,3834,3849,3863,3878,3892,3907,3921,3936,3950,3965,3979,3994,4008,4023,4037,4052,4066,4081,4095
// gama 3
   0, 414,414,414,414,414,414,414,414,414,414,414,414,414,414,414,415,415,415,415,415,416,416,416,416,417,417,418,418,418,419,420,420,421,421,422,423,424,425,425,426,427,428,430,431,432,433,435,436,437,439,441,442,444,446,448,450,451,454,456,458,460,463,465,468,470,473,476,479,482,485,488,491,495,498,502,505,509,513,517,521,525,529,534,538,543,547,552,557,562,567,573,578,584,589,595,601,607,613,619,626,632,639,646,653,660,667,675,682,690,697,705,713,722,730,739,747,756,765,774,783,793,803,813,822,833,843,854,864,875,886,896,908,919,931,943,955,967,980,992,1005,1017,1031,1044,1058,1071,1085,1099,1114,1128,1143,1157,1173,1188,1204,1219,1235,1251,1268,1284,1301,1317,1335,1352,1370,1387,1406,1424,1443,1461,1480,1499,1519,1538,1558,1578,1599,1618,1640,1660,1682,1703,1725,1747,1770,1791,1815,1837,1861,1884,1908,1931,1956,1980,2004,2030,2054,2081,2105,2132,2158,2185,2211,2239,2266,2294,2321,2350,2378,2408,2436,2466,2494,2525,2555,2586,2616,2648,2678,2711,2742,2775,2806,2840,2872,2907,2939,2974,3007,3043,3077,3113,3148,3185,3220,3257,3293,3331,3367,3406,3443,3483,3520,3560,3598,3639,3678,3720,3759,3801,3841,3884,3925,3969,4010,4095	
	}
} ;


const  unsigned int dmx_play_speed[dmx_play_speed_level] =	// speed level from 0 ~ 9 level 越小速度越快
//{ 1,5,10,20,40,60,100,150,300,600} ; // old
//  { 2,4,6,10,15,20,30,40,60,100} ; // new test 106/03/14
//{ 1,2,3,4,6,12,24,48,96,192} ; // new test 109/11/19
//{ 1,2,3,4,6,12,24,48,96,192} ; // new test 109/11/19 
// Level 0最快 <<<<<<<<      >>>>>>>>>>>>>>>> Level 9最慢

// for new app chage level 0:slow  ,  9:fast 

//{ 384,192,96,48,24,16,8,4,2,1} ; // @ tim17 == 4.16ms  // 8: standard 30fps( speed = 6 ), T0_NUM  8 
{ 768,384,192,96,48,32,16,8,4,2} ; // @ tim17 == 2.08ms  // 8: standard 30fps( speed = 6 ) , T0_NUM 修改成  16 



// bright 
// 最小 0  >>>>>>>>>>>>>>>>>>>  最大7 共8段, 8,9 和7 相同 
const char *s_empty = "                         " ; // add 3 char
const char *ms_id00 = "/ID00/SEG0" ;
const char *ss_id01 = "/ID01/SEG0" ;
const char *s_s = "/" ;                             // new 
const char *s_id = "/ID" ;
const char *s_seg = "/SEG0" ;

const char *s_noo = ".NOO" ;
const char *s_acc = ".ACC" ;
const char *s_fpp = ".FPP" ;
const char *s_fvar[100] =
{
"00","01","02","03","04","05","06","07","08","09",
"10","11","12","13","14","15","16","17","18","19",
"20","21","22","23","24","25","26","27","28","29",
"30","31","32","33","34","35","36","37","38","39",
"40","41","42","43","44","45","46","47","48","49",
"50","51","52","53","54","55","56","57","58","59",
"60","61","62","63","64","65","66","67","68","69",
"70","71","72","73","74","75","76","77","78","79",
"80","81","82","83","84","85","86","87","88","89",
"90","91","92","93","94","95","96","97","98","99" 
} ;



const char *s_chvar_24[16] =    // CT-DX24
{ // CH_MODE SD 目錄夾
//0 	1    2     3    4    5    6   7    8    9    10   11   12   13   14   15( UI 人機使用 )
"31","11","12","13","14","12","41","41","41","41","41","41","41","41","41","61"  
} ;

const char *s_chvar_224[16] =    // CT-DX224
{ // CH_MODE SD 目錄夾 
//0 	1    2     3    4    5    6   7    8    9    10   11   12   13   14   15( UI 人機使用 )
"31","21","22","23","24","22","41","41","41","41","41","41","41","41","41","62"  
} ;




static unsigned char const default_pw[4]=   // pw="5555" 
{	
	0x35,0x35,0x35,0x35 	
} ;

static unsigned int const pgm_still[8][4] = {  // static image program 
//  r   g   b   w     
 {  0,  0,  0,255}, // " W " 
 { 255,  0,  0,  0},// " R " 
 {   0,255,  0,  0}, // " G " 
 {   0,  0,255,  0}, // " B " 
 { 255,255,  0,  0}, // " RG " 
 {   0,255,255,  0}, // " GB " 
 { 255,  0,255,  0}, // " RB " 
 { 255,128,  0,  0}, // " orange"
};

const  unsigned char default_eeprom[57] = { // from 00 .. 56 
5,5,5,5,0,1,8,6,7,0,255,0,255,0,0,0,255,1,1,12,31,18,0,22,0,8,6,7,0,255,0,255,0,0,0,255,0,1,1,12,31,18,0,22,0,8,6,7,0,255,0,255,0,0,0,255,0	
} ;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);

/* USER CODE BEGIN PFP */
void Check_cmd(void);  // uart2
void Cpy_cmd(void);     // uart2
void Parse_cmd(void);  // uart2
void Check_cmd2(void);  // uart6
void Cpy_cmd2(void);     // uart6
void Parse_cmd2(void);  // uart6


void load_pgm(void);
void load_speed(void);
void load_brightness(void);
void sd_init(void) ;
void sd_opendir(void) ;
void sd_code(void) ;
int fputc(int c,FILE * f) ;
void mode1_output(void);
void eeprom2ram(void);
void ram2eeprom(void);
void cmpeepromram(void);
void holiday_checktimer2(void);

extern void MX_DMA_Init(void);
extern void MX_GPIO_Init(void);
extern void MX_DMA_Init(void);
extern void MX_SDIO_SD_Init(void);
extern void MX_FATFS_Init(void);
extern void MX_TIM12_Init(void);
extern void MX_TIM13_Init(void);
extern void MX_TIM14_Init(void);
extern void MX_UART4_Init(void);
extern void MX_UART7_Init(void);
extern void MX_UART8_Init(void);
extern void MX_USART1_UART_Init(void);
extern void MX_USART2_UART_Init(void);
extern void MX_USART6_UART_Init(void);
extern void MX_RTC_Init(void);
extern void MX_TIM1_Init(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void holiday_checktimer2(void)
{
	if( 	(( temp_min1 >= temp_min2 )  && ( temp_min1 <  temp_min3	 )  && ( temp_min2 <  temp_min3	 ) ) // normal t3>t2
	||  ( ( ( temp_min1 >= temp_min2 )  || ( temp_min1 <  temp_min3	 ) )  && ( temp_min3 <  temp_min2	 ) ) // over 24:00 				
			) 
		{	
				
			if( holiday_flag == 0 )
			{		
				autooutput_trig = 1 ;	// off -> on 觸發中 
			}
			holiday_flag = 1 ;										
		}
		else // not on time , check standard settings ( for on time2'time not match )( timer2 無效時間 )
		{		
			if( holiday_flag == 1 )  
			{		
				autooutput_trig = 1 ;	// on -> off 觸發中
				trig_test = 1 ;
			}	
			holiday_flag = 0 ;							
		}			
}

void cmpeepromram(void) // check all eeprom is same as ram ? if not then copy to EE_WriteBuf
{
 if( mode != 0x02 )
 {		
	// password
	//if( memcmp(device_pw,EE_WriteBuf,4) != 0 )goto eeprom_change ;	
	if( device_pw[0] != EE_WriteBuf[0] )goto eeprom_change ;
	if( device_pw[1] != EE_WriteBuf[1] )goto eeprom_change ;
	if( device_pw[2] != EE_WriteBuf[2] )goto eeprom_change ;
	if( device_pw[3] != EE_WriteBuf[3] )goto eeprom_change ;
	 
	// mode
	if( mode != EE_WriteBuf[4] )goto eeprom_change ; 	
	// manu mmode 
	if( manual_flag != EE_WriteBuf[5] )goto eeprom_change ; 
	if( program != EE_WriteBuf[6] )goto eeprom_change ; 
	if( speed != EE_WriteBuf[7] )goto eeprom_change ; 
	if( brightness != EE_WriteBuf[8] )goto eeprom_change ; 
	 
	if( p08_r_pwm != ((uint16_t)(EE_WriteBuf[9]<<8) + EE_WriteBuf[10] ) )goto eeprom_change ; 
	if( p08_g_pwm != ((uint16_t)(EE_WriteBuf[11]<<8) + EE_WriteBuf[12] ) )goto eeprom_change ; 
	if( p08_b_pwm != ((uint16_t)(EE_WriteBuf[13]<<8) + EE_WriteBuf[14] ) )goto eeprom_change ; 
	if( p08_w_pwm != ((uint16_t)(EE_WriteBuf[15]<<8) + EE_WriteBuf[16] ) )goto eeprom_change ; 
	 
	// Auto[1]	
	if( Auto[1].onmonth != EE_WriteBuf[17] )goto eeprom_change ;
	if( Auto[1].ondate != EE_WriteBuf[18] )goto eeprom_change ;
	if( Auto[1].offmonth != EE_WriteBuf[19] )goto eeprom_change ;
	if( Auto[1].offdate != EE_WriteBuf[20] )goto eeprom_change ;
	if( Auto[1].onhour != EE_WriteBuf[21] )goto eeprom_change ;
	if( Auto[1].onminute != EE_WriteBuf[22] )goto eeprom_change ;
	if( Auto[1].offhour != EE_WriteBuf[23] )goto eeprom_change ;
	if( Auto[1].offminute != EE_WriteBuf[24] )goto eeprom_change ;
	if( Auto[1].pgm != EE_WriteBuf[25] )goto eeprom_change ;
	if( Auto[1].speed != EE_WriteBuf[26] )goto eeprom_change ;
	if( Auto[1].brightness != EE_WriteBuf[27] )goto eeprom_change ;
	
	if( Auto[1].r_pwm != ((uint16_t)(EE_WriteBuf[28]<<8) + EE_WriteBuf[29] ) )goto eeprom_change ;
	
	if( Auto[1].g_pwm != ((uint16_t)(EE_WriteBuf[30]<<8) + EE_WriteBuf[31] ) )goto eeprom_change ;
	
	if( Auto[1].b_pwm != ((uint16_t)(EE_WriteBuf[32]<<8) + EE_WriteBuf[33] ) )goto eeprom_change ;
	
	if( Auto[1].w_pwm != ((uint16_t)(EE_WriteBuf[34]<<8) + EE_WriteBuf[35] ) )goto eeprom_change ;
	
	 
	if( normalday_sw != EE_WriteBuf[36] )goto eeprom_change ; 
	
	// Auto[2]	
	if( Auto[2].onmonth != EE_WriteBuf[37] )goto eeprom_change ;
	if( Auto[2].ondate != EE_WriteBuf[38] )goto eeprom_change ;
	if( Auto[2].offmonth != EE_WriteBuf[39] )goto eeprom_change ;
	if( Auto[2].offdate != EE_WriteBuf[40] )goto eeprom_change ;
	if( Auto[2].onhour != EE_WriteBuf[41] )goto eeprom_change ;
	if( Auto[2].onminute != EE_WriteBuf[42] )goto eeprom_change ;
	if( Auto[2].offhour != EE_WriteBuf[43] )goto eeprom_change ;
	if( Auto[2].offminute != EE_WriteBuf[44] )goto eeprom_change ;
	if( Auto[2].pgm != EE_WriteBuf[45] )goto eeprom_change ;
	if( Auto[2].speed != EE_WriteBuf[46] )goto eeprom_change ;
	if( Auto[2].brightness != EE_WriteBuf[47] )goto eeprom_change ;
	if( Auto[2].r_pwm != ((uint16_t)(EE_WriteBuf[48]<<8) + EE_WriteBuf[49] ) )goto eeprom_change ;
	if( Auto[2].g_pwm != ((uint16_t)(EE_WriteBuf[50]<<8) + EE_WriteBuf[51] ) )goto eeprom_change ;
	if( Auto[2].b_pwm != ((uint16_t)(EE_WriteBuf[52]<<8) + EE_WriteBuf[53] ))goto eeprom_change ;
	if( Auto[2].w_pwm != ((uint16_t)(EE_WriteBuf[54]<<8) + EE_WriteBuf[55] ) )goto eeprom_change ;	
		
 	if( holiday_sw != EE_WriteBuf[56] )goto eeprom_change ; 		
	// ColdStart 	 
 	if( ColdStart_H != EE_WriteBuf[126] )goto eeprom_change ; 		
 	if( ColdStart_L != EE_WriteBuf[127] )goto eeprom_change ; 		
  return ;
	
eeprom_change:
		ram2eeprom();
		if(HAL_I2C_Mem_Write(&hi2c2, ADDR_24LC512_Write, 0, I2C_MEMADD_SIZE_16BIT,EE_WriteBuf,EE_BufSize, 0x10) != HAL_OK)
			Error_Handler();								
		//printf("\r\n EEPROM update .....");		
	} 		
}

void eeprom2ram(void) 
{		
	//if( memcpy(&device_pw,&EE_ReadBuf,4) != 0 )Error_Handler();
	device_pw[0] = EE_ReadBuf[0]  ;
	device_pw[1] = EE_ReadBuf[1]  ;
	device_pw[2] = EE_ReadBuf[2]  ;
	device_pw[3] = EE_ReadBuf[3]  ;
	
	// mode
	mode = EE_ReadBuf[4] ;
	// manu mmode 
	manual_flag = EE_ReadBuf[5] ;
	program = EE_ReadBuf[6] ;
	speed = EE_ReadBuf[7] ;
	brightness = EE_ReadBuf[8] ;
	
	p08_r_pwm = ((uint16_t)(EE_WriteBuf[9] <<8) + EE_WriteBuf[10]) ;
	p08_g_pwm = ((uint16_t)(EE_WriteBuf[11]<<8) + EE_WriteBuf[12]) ;
	p08_b_pwm = ((uint16_t)(EE_WriteBuf[13]<<8) + EE_WriteBuf[14]) ;
	p08_w_pwm = ((uint16_t)(EE_WriteBuf[15]<<8) + EE_WriteBuf[16]) ;
	// Auto[1]	
	//if( memcpy(&Auto[1],&EE_ReadBuf[13],15) != 0 )Error_Handler(); // 此寫法不可用
	Auto[1].onmonth = EE_ReadBuf[17]  ;
	Auto[1].ondate  = EE_ReadBuf[18]   ;
	Auto[1].offmonth = EE_ReadBuf[19]  ;
	Auto[1].offdate = EE_ReadBuf[20]   ;
	Auto[1].onhour = EE_ReadBuf[21]   ;
	Auto[1].onminute = EE_ReadBuf[22]   ;
	Auto[1].offhour = EE_ReadBuf[23]   ;
	Auto[1].offminute = EE_ReadBuf[24]   ;
	Auto[1].pgm = EE_ReadBuf[25]   ;
	Auto[1].speed = EE_ReadBuf[26]   ;
	Auto[1].brightness = EE_ReadBuf[27]   ;
	Auto[1].r_pwm = ((uint16_t)(EE_WriteBuf[28]<<8) + EE_WriteBuf[29] )  ;
	Auto[1].g_pwm = ((uint16_t)(EE_WriteBuf[30]<<8) + EE_WriteBuf[31] )  ;
	Auto[1].b_pwm = ((uint16_t)(EE_WriteBuf[32]<<8) + EE_WriteBuf[33] )   ;
	Auto[1].w_pwm = ((uint16_t)(EE_WriteBuf[34]<<8) + EE_WriteBuf[35] )   ;	
	normalday_sw = EE_ReadBuf[36]   ;
	// Auto[2]	
	Auto[2].onmonth = EE_ReadBuf[37]  ;
	Auto[2].ondate  = EE_ReadBuf[38]   ;
	Auto[2].offmonth = EE_ReadBuf[39]  ;
	Auto[2].offdate = EE_ReadBuf[40]   ;
	Auto[2].onhour = EE_ReadBuf[41]   ;
	Auto[2].onminute = EE_ReadBuf[42]   ;
	Auto[2].offhour = EE_ReadBuf[43]   ;
	Auto[2].offminute = EE_ReadBuf[44]   ;
	Auto[2].pgm = EE_ReadBuf[45]   ;
	Auto[2].speed = EE_ReadBuf[46]   ;
	Auto[2].brightness = EE_ReadBuf[47]   ;
	Auto[2].r_pwm = ((uint16_t)(EE_WriteBuf[48]<<8) + EE_WriteBuf[49] )  ;
	Auto[2].g_pwm = ((uint16_t)(EE_WriteBuf[50]<<8) + EE_WriteBuf[51] )  ;
	Auto[2].b_pwm = ((uint16_t)(EE_WriteBuf[52]<<8) + EE_WriteBuf[53] )   ;
	Auto[2].w_pwm = ((uint16_t)(EE_WriteBuf[54]<<8) + EE_WriteBuf[55] )   ;
	holiday_sw = EE_ReadBuf[56] ;
	
	ch_mode = EE_ReadBuf[125] ;
	ColdStart_H = EE_ReadBuf[126] ;
	ColdStart_L = EE_ReadBuf[127] ;
}

void ram2eeprom(void) 
{	
	uint8_t tt;
	uint16_t *pp;
	//password
	//if( memcpy(&EE_WriteBuf[0],&device_pw[0],4) != 0 )Error_Handler();
	for(tt=0 ; tt<4 ;tt++)
	{
		EE_WriteBuf[tt]= device_pw[tt] ;
	}	
	// mode
	EE_WriteBuf[4] = mode ;	
	// manu mmode 
	
	EE_WriteBuf[5] = manual_flag ;	
	EE_WriteBuf[6] = program ;
	EE_WriteBuf[7] = speed ;
	EE_WriteBuf[8] = brightness ;
	
	EE_WriteBuf[9] =  0x00 ;
	EE_WriteBuf[10] = (uint8_t)p08_r_pwm ;
	EE_WriteBuf[11] =  0x00 ;
	EE_WriteBuf[12] = (uint8_t)p08_g_pwm ;
	EE_WriteBuf[13] =  0x00 ;
	EE_WriteBuf[14] = (uint8_t)p08_b_pwm ;
	EE_WriteBuf[15] =  0x00 ;
	EE_WriteBuf[16] = (uint8_t)p08_w_pwm ;
	
	// Auto[1]	
	//if( memcpy(&EE_WriteBuf[13],&Auto[1],15) != 0 )Error_Handler();	
	EE_WriteBuf[17] = Auto[1].onmonth ;
	EE_WriteBuf[18] = Auto[1].ondate ;
	EE_WriteBuf[19] = Auto[1].offmonth ;
	EE_WriteBuf[20] = Auto[1].offdate ;
	EE_WriteBuf[21] = Auto[1].onhour ;
	EE_WriteBuf[22] = Auto[1].onminute ;
	EE_WriteBuf[23] = Auto[1].offhour ;
	EE_WriteBuf[24] = Auto[1].offminute ;
	EE_WriteBuf[25] = Auto[1].pgm ;
	EE_WriteBuf[26] = Auto[1].speed ;
	EE_WriteBuf[27] = Auto[1].brightness ;
	
	EE_WriteBuf[28] = 0x00 ;
	EE_WriteBuf[29] = (uint8_t)Auto[1].r_pwm ;
	EE_WriteBuf[30] = 0x00 ;	
	EE_WriteBuf[31] = (uint8_t)Auto[1].g_pwm ;
	EE_WriteBuf[32] = 0x00 ;	
	EE_WriteBuf[33] = (uint8_t)Auto[1].b_pwm ;
	EE_WriteBuf[34] = 0x00 ;	
	EE_WriteBuf[35] = (uint8_t)Auto[1].w_pwm ;
	
	EE_WriteBuf[36] = normalday_sw ;
	// Auto[2]	
	//if( memcpy(&EE_WriteBuf[29],&Auto[2],15) != 0 )Error_Handler();
	EE_WriteBuf[37] = Auto[2].onmonth ;
	EE_WriteBuf[38] = Auto[2].ondate ;
	EE_WriteBuf[39] = Auto[2].offmonth ;
	EE_WriteBuf[40] = Auto[2].offdate ;
	EE_WriteBuf[41] = Auto[2].onhour ;
	EE_WriteBuf[42] = Auto[2].onminute ;
	EE_WriteBuf[43] = Auto[2].offhour ;
	EE_WriteBuf[44] = Auto[2].offminute ;
	EE_WriteBuf[45] = Auto[2].pgm ;
	EE_WriteBuf[46] = Auto[2].speed ;
	EE_WriteBuf[47] = Auto[2].brightness ;
	
	EE_WriteBuf[48] = 0x00 ;
	EE_WriteBuf[49] = (uint8_t)Auto[2].r_pwm ;
	EE_WriteBuf[50] = 0x00 ;	
	EE_WriteBuf[51] = (uint8_t)Auto[2].g_pwm ;
	EE_WriteBuf[52] = 0x00 ;	
	EE_WriteBuf[53] = (uint8_t)Auto[2].b_pwm ;
	EE_WriteBuf[54] = 0x00 ;	
	EE_WriteBuf[55] = (uint8_t)Auto[2].w_pwm ;

  EE_WriteBuf[56] = holiday_sw ;	
	
	EE_WriteBuf[125] = ch_mode ;
	EE_WriteBuf[126] = ColdStart_H ;
	EE_WriteBuf[127] = ColdStart_L ;
}




void UsartReceive_IDLE(UART_HandleTypeDef *huart)  
{  
	  uint16_t dd,ee ;
    uint32_t temp,temp2;  
  
    if((__HAL_UART_GET_FLAG(huart,UART_FLAG_IDLE) != RESET))  
    {   
			__HAL_UART_CLEAR_IDLEFLAG(huart);
			HAL_UART_DMAStop(huart); 
 
      if(huart->Instance == huart4.Instance)    						
      {
				 temp = huart4.hdmarx->Instance->NDTR;  // Read DMA stream x number of data register
				 UsartType1.RX_Size =  64 - temp;   
				 ulen = UsartType1.RX_Size ;	  // Get the length of the data 
				 // Get number of bytes we can copy to the end of buffer 
				 tocopy = UART_BUFFER_SIZE - Write;  // the space in UART_BUFFER we can used !    	  
				 // Check how many bytes to copy 
				 if (tocopy > ulen) 
				 {
						tocopy = ulen;
				 }
				 // Write received data for UART main buffer for manipulation later 
				 //memcpy(&UART_Buffer[Write], ptr, tocopy);   //Copy first part 
				 for( dd = 0 ; dd<tocopy ; dd++ )UART_Buffer[dd+Write] = UsartType1.RX_pData[dd] ;			
				 Write += tocopy; // Correct values for remaining data 
				 ulen -= tocopy;
				 if (ulen)  // If still data to write for beginning of buffer 
				 {
						//memcpy(&UART_Buffer[0], ptr, len);      // Don't care if we override Read pointer now 
						for( dd = 0 ; dd<ulen ; dd++ )UART_Buffer[dd] = UsartType1.RX_pData[dd+tocopy] ;	
						Write = ulen;			
				 }					
				 huart->hdmarx->Instance->NDTR = 0;                   // Clear DMA stream x number of data register    	  
				 HAL_UART_Receive_DMA(&huart4,UsartType1.RX_pData,64);
				 __HAL_UART_ENABLE_IT(&huart4, UART_IT_IDLE); // UART1 read data register not empty ( new add )	
				//Check_cmd() ;				 
			 } 
			
      if(huart->Instance == huart6.Instance)    						
      {
				 temp2 = huart6.hdmarx->Instance->NDTR;  // Read DMA stream x number of data register
				 UsartType2.RX2_Size =  64 - temp2;   
				 ulen2 = UsartType2.RX2_Size ;	  // Get the length of the data 
				 // Get number of bytes we can copy to the end of buffer 
				 tocopy2 = UART6_BUFFER_SIZE - Write2;  // the space in UART_BUFFER we can used !    	  
				 // Check how many bytes to copy 
				 if (tocopy2 > ulen2) 
				 {
						tocopy2 = ulen2;
				 }
				 // Write received data for UART main buffer for manipulation later 
				 //memcpy(&UART_Buffer[Write], ptr, tocopy);   //Copy first part 
				 for( ee = 0 ; ee<tocopy2 ; ee++ )UART6_Buffer[ee+Write2] = UsartType2.RX2_pData[ee] ;			
				 Write2 += tocopy2; // Correct values for remaining data 
				 ulen2 -= tocopy2;
				 if (ulen2)  // If still data to write for beginning of buffer 
				 {
						//memcpy(&UART_Buffer[0], ptr, len);      // Don't care if we override Read pointer now 
						for( ee = 0 ; ee<ulen2 ; ee++ )UART6_Buffer[ee] = UsartType2.RX2_pData[ee+tocopy2] ;	
						Write2 = ulen2;			
				 }					
				 huart->hdmarx->Instance->NDTR = 0;                   // Clear DMA stream x number of data register    	  
				 HAL_UART_Receive_DMA(&huart6,UsartType2.RX2_pData,64);
				 __HAL_UART_ENABLE_IT(&huart6, UART_IT_IDLE); // UART1 read data register not empty ( new add )	
				//Check_cmd2() ;				 
			 } 			 			 						 
			 
		 }
}

void delayUS(uint32_t us) {
	volatile uint32_t counter = 7*us;
	while(counter--);
}

static void CH_mode_init(void)  
{		
  mode = 0 ;  // manual mode 
	manual_flag = 1 ; 
	normalday_flag = 0 ;
	holiday_flag = 0 ;	
  factory_flag = 0 ;
// need to read from uart2
	
//>>> set manual initial >>>>>>>>>>>>>>>>>>>>>>>>>>	
	if( (ch_mode == 0x00) || (ch_mode == CH_1) )	
  {
		p08_w_pwm = 255 ; // fixed 
		p08_r_pwm = 0 ;	
		p08_g_pwm = 0 ;			
		p08_b_pwm = 0 ;		
		next_w_pwm = 	p08_w_pwm ;	
		next_r_pwm = 	p08_r_pwm ;	
		next_g_pwm = 	p08_g_pwm ;	
		next_b_pwm = 	p08_b_pwm ;	
		program = 0x08 ;
		speed = 6 ;
	  brightness = 07 ; 		
	}			
	else if( (ch_mode == CH_2) || (ch_mode == CH_5) )
	{	
		p08_r_pwm = 255 ;
		p08_g_pwm = 255 ;	
		p08_b_pwm = 0 ;	
		p08_w_pwm = 0 ;	
		next_r_pwm = 	p08_r_pwm ;	
		next_g_pwm = 	p08_g_pwm ;	
		next_b_pwm = 	p08_b_pwm ;	
		next_w_pwm = 	p08_w_pwm ;	

		program = 0x08 ;
		speed = 6 ;
	  brightness = 07 ;  		
	}				
	else if( ch_mode == CH_3 )
	{	
		p08_r_pwm = 255 ;
		p08_g_pwm = 255 ;
		p08_b_pwm = 255 ;
		p08_w_pwm = 0 ;
		next_r_pwm = 	p08_r_pwm ;	
		next_g_pwm = 	p08_g_pwm ;	
		next_b_pwm = 	p08_b_pwm ;	
		next_w_pwm = 	p08_w_pwm ;		
		program = 0x00 ;
		speed = 6 ;
	  brightness = 07 ;  		
	}		
	else if( ch_mode == CH_4 )
	{	
		p08_r_pwm = 0 ;
		p08_g_pwm = 0 ;
		p08_b_pwm = 255 ;
		p08_w_pwm = 0 ;
		next_r_pwm = 	p08_r_pwm ;	
		next_g_pwm = 	p08_g_pwm ;	
		next_b_pwm = 	p08_b_pwm ;	
		next_w_pwm = 	p08_w_pwm ;		
		program = 0x00 ;
		speed = 6 ;
	  brightness = 07 ;  						
	}		
	else if( ch_mode > CH_5 )
	{	
		p08_r_pwm = 0 ;
		p08_g_pwm = 0 ;
		p08_b_pwm = 0 ;
		p08_w_pwm = 0 ;
		next_r_pwm = 	p08_r_pwm ;	
		next_g_pwm = 	p08_g_pwm ;	
		next_b_pwm = 	p08_b_pwm ;	
		next_w_pwm = 	p08_w_pwm ;			
		program = 0x00 ;
		speed = 6 ;
	  brightness = 07 ;  						
	}		
	
	if( next_program <= 0x08 )
  {
		next_r_pwm = 	p08_r_pwm ;	
		next_g_pwm = 	p08_g_pwm ;	
		next_b_pwm = 	p08_b_pwm ;	
		next_w_pwm = 	p08_w_pwm ;	
	}		
	load_speed();
	load_brightness();
	load_pgm();
	M_tx_flag = 1 ; // 立即傳送同步通信訊息旗標 = 1															
	file_int_flag = 1 ; 							

	
//>>> set color ring intitial >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>		
// set D01 initial 	, time is same as RTC use BCD format !
  Auto[1].onmonth = 0x00 ; // -----no used,just give a initial value
	Auto[1].ondate = 0x00 ;  // -----no used,just give a initial value 
	Auto[1].offmonth = 0x00 ; // -----no used,just give a initial value
	Auto[1].offdate = 0x00 ; // -----no used,just give a initial value		
	Auto[1].onhour =  0x18 ;  // 0x18  start time 18:00 
	Auto[1].onminute = 0x00 ; // 0x00  
	Auto[1].offhour =  0x22 ; // 0x22  end time : 22:00
	Auto[1].offminute = 0x00 ; // 0x00 
	Auto[1].pgm = 0x00  ; // default : white	(  this is auto mode program use bcd format )
	Auto[1].speed = 6  ; // hex format  ( max = 0~ 9 ) 
	Auto[1].brightness = 0x07  ; // hex format  ( max = 00~ 07 )		
  if( (ch_mode == 0x00) || (ch_mode == CH_1) )
	{	
		Auto[1].r_pwm = 0 ;
		Auto[1].g_pwm = 0 ;
		Auto[1].b_pwm = 0 ;
		Auto[1].w_pwm = 255 ;
	}
  else
	{
		Auto[1].r_pwm = 255 ;
		Auto[1].g_pwm = 255 ;
		Auto[1].b_pwm = 0 ;
		Auto[1].w_pwm = 0 ;		
	}		

// set D02 initial 	, time is same as RTC use BCD format !
  Auto[2].onmonth = 0x01 ; //  start date : 01/01
	Auto[2].ondate = 0x01 ; // 
	Auto[2].offmonth = 0x02 ; //  end date : 02/01
	Auto[2].offdate = 0x01 ; //	
	Auto[2].onhour =  0x18 ;  // 0x18  start time 18:00 
	Auto[2].onminute = 0x00 ; // 0x00  
	Auto[2].offhour =  0x22 ; // 0x22  end time : 22:00
	Auto[2].offminute = 0x00 ; // 0x00 
	Auto[2].pgm = 0x00  ; // default : white	(  this is auto mode program use bcd format )
	Auto[2].speed = 6  ; // hex format  ( max = 0~ 9 ) 
	Auto[2].brightness = 0x07  ; // hex format  ( max = 00~ 07 )		
  if( (ch_mode == 0x00) || (ch_mode == CH_1) )
	{	
		Auto[2].r_pwm = 0 ;
		Auto[2].g_pwm = 0 ;
		Auto[2].b_pwm = 0 ;
		Auto[2].w_pwm = 255 ;
	}
  else
	{
		Auto[2].r_pwm = 255 ;
		Auto[2].g_pwm = 255 ;
		Auto[2].b_pwm = 0 ;
		Auto[2].w_pwm = 0 ;		
	}		
	
	if( (ch_mode <= CH_5 ) || (ch_mode == 15 ) )
		output_enable = 1 ;
	else
		output_enable = 0 ;
}

static void BLE_rename(void)  
{										

// temp use old ble name for test old app......	

#ifdef CT_DX24B
	  if( ch_mode == CH_0 ) // dim for CT_DX24B
    {	
			// send AT+NAME=DIM-1
			// 41 54 2b 4e 41 4d 45 3d 44 49 4d 2d 31
			tx_buf[0] = 0x41 ;tx_buf[1] = 0x54 ;tx_buf[2] = 0x2b ;tx_buf[3] = 0x4e ;tx_buf[4] = 0x41 ;
			tx_buf[5] = 0x4d ;tx_buf[6] = 0x45 ;tx_buf[7] = 0x3d ;tx_buf[8] = 0x44 ;tx_buf[9] = 0x49 ;
			tx_buf[10] = 0x4d ;tx_buf[11] = 0x2d ;	tx_buf[12] = 0x31 ;	
			HAL_UART_Transmit(&huart4,tx_buf,13,0xffff) ;						
		}
		else 
		{
			if( (ch_mode <= CH_5 )&& ( ch_mode > 0 ) )// dmx512 for CT_DX24B
			{
				// send AT+NAME=4DMX-N
				// 41 54 2b 4e 41 4d 45 3d 34 44 4d 58 2d xx
				tx_buf[0] = 0x41 ;tx_buf[1] = 0x54 ;tx_buf[2] = 0x2b ;tx_buf[3] = 0x4e ;tx_buf[4] = 0x41 ;
				tx_buf[5] = 0x4d ;tx_buf[6] = 0x45 ;tx_buf[7] = 0x3d ;tx_buf[8] = 0x34 ;tx_buf[9] = 0x44 ;tx_buf[10] = 0x4d ;
				tx_buf[11] = 0x58 ;tx_buf[12] = 0x2d ;
				if( ch_mode == CH_1 )tx_buf[13] = 0x31 ;	
				else if( ch_mode == CH_2 )tx_buf[13] = 0x32 ;	
				else if( ch_mode == CH_3 )tx_buf[13] = 0x33 ;	
				else if( ch_mode == CH_4 )tx_buf[13] = 0x34 ;		
				else if( ch_mode == CH_5 )tx_buf[13] = 0x32 ;	// for ww+w color dimmer use only				
				HAL_UART_Transmit(&huart4,tx_buf,14,0xffff) ;	
      }
			else if( (ch_mode > CH_5) && ( ch_mode <= 9 ) ) // no use for CT_DX24B	
			{
				// send AT+NAME=unknow
				// 41 54 2b 4e 41 4d 45 3d 75 6e 6b 6e 6f 77
				tx_buf[0] = 0x41 ;tx_buf[1] = 0x54 ;tx_buf[2] = 0x2b ;tx_buf[3] = 0x4e ;tx_buf[4] = 0x41 ;
				tx_buf[5] = 0x4d ;tx_buf[6] = 0x45 ;tx_buf[7] = 0x3d ;tx_buf[8] = 0x75 ;tx_buf[9] = 0x6e ;tx_buf[10] = 0x6b ;
				tx_buf[11] = 0x6e ;tx_buf[12] = 0x6f ;tx_buf[13] = 0x77 ;  	  		    
				HAL_UART_Transmit(&huart4,tx_buf,14,0xffff) ;				
				HAL_GPIO_WritePin(GPIOF, GPIO_PIN_15, GPIO_PIN_SET); // PF15 = 1 ,dmx led = 1	 ( no device error message )												
			}
		}
  	HAL_Delay(3000);	
		HAL_IWDG_Refresh(&hiwdg);

#endif 

#ifdef CT_DX224B  // 24 Port dmx512
	  if( ch_mode == CH_0 )  // dim for CT_DX224B
    {	
			// send AT+NAME=DIM-1
			// 41 54 2b 4e 41 4d 45 3d 44 49 4d 2d 31
			tx_buf[0] = 0x41 ;tx_buf[1] = 0x54 ;tx_buf[2] = 0x2b ;tx_buf[3] = 0x4e ;tx_buf[4] = 0x41 ;
			tx_buf[5] = 0x4d ;tx_buf[6] = 0x45 ;tx_buf[7] = 0x3d ;tx_buf[8] = 0x44 ;tx_buf[9] = 0x49 ;
			tx_buf[10] = 0x4d ;tx_buf[11] = 0x2d ;	tx_buf[12] = 0x31 ;	
			HAL_UART_Transmit(&huart4,tx_buf,13,0xffff) ;						
		}
		else 
		{	if(  (ch_mode <= CH_5 )&& ( ch_mode > 0 ) )// dmx for CT_DX224B
			{	
				// send AT+NAME=24DMX-N
				// 41 54 2b 4e 41 4d 45 3d 32 34 44 4d 58 2d xx
				tx_buf[0] = 0x41 ;tx_buf[1] = 0x54 ;tx_buf[2] = 0x2b ;tx_buf[3] = 0x4e ;tx_buf[4] = 0x41 ;
				tx_buf[5] = 0x4d ;tx_buf[6] = 0x45 ;tx_buf[7] = 0x3d ;tx_buf[8] = 0x32 ;tx_buf[9] = 0x34 ;
				tx_buf[10] = 0x44 ;tx_buf[11] = 0x4d ;	tx_buf[12] = 0x58 ;tx_buf[13] = 0x2d ;
				if( ch_mode == CH_1 )tx_buf[14] = 0x31 ;	
				else if( ch_mode == CH_2 )tx_buf[14] = 0x32 ;	
				else if( ch_mode == CH_3 )tx_buf[14] = 0x33 ;	
				else if( ch_mode == CH_4 )tx_buf[14] = 0x34 ;		
				else if( ch_mode == CH_5 )tx_buf[14] = 0x32 ;	// for ww+w color dimmer use only	  	  		    				
				HAL_UART_Transmit(&huart4,tx_buf,15,0xffff) ;	
			}	
			else if( (ch_mode > CH_5 ) && ( ch_mode <= 9 ) ) // no use for CT_DX224B	
			{
				// send AT+NAME=unknow
				// 41 54 2b 4e 41 4d 45 3d 75 6e 6b 6e 6f 77
				tx_buf[0] = 0x41 ;tx_buf[1] = 0x54 ;tx_buf[2] = 0x2b ;tx_buf[3] = 0x4e ;tx_buf[4] = 0x41 ;
				tx_buf[5] = 0x4d ;tx_buf[6] = 0x45 ;tx_buf[7] = 0x3d ;tx_buf[8] = 0x75 ;tx_buf[9] = 0x6e ;tx_buf[10] = 0x6b ;
				tx_buf[11] = 0x6e ;tx_buf[12] = 0x6f ;tx_buf[13] = 0x77 ;  	  		    
				HAL_UART_Transmit(&huart4,tx_buf,14,0xffff) ;				
				HAL_GPIO_WritePin(GPIOF, GPIO_PIN_15, GPIO_PIN_SET); // PF15 = 1 ,dmx led = 1	 ( no device error message )												
			}
		}
		HAL_Delay(3000);
		HAL_IWDG_Refresh(&hiwdg);		
#endif 

	// send AT+RESET( reset E104_BT05 )
	// 41 54 2b 52 45 53 45 54
		tx_buf[0] = 0x41 ;tx_buf[1] = 0x54 ;tx_buf[2] = 0x2b ;tx_buf[3] = 0x52 ;tx_buf[4] = 0x45 ;
		tx_buf[5] = 0x53 ;tx_buf[6] = 0x45 ;tx_buf[7] = 0x54 ;		
		HAL_UART_Transmit(&huart4,tx_buf,8,0xffff) ;					
  	HAL_Delay(500);
		HAL_IWDG_Refresh(&hiwdg);	
}


int fputc(int c, FILE * f)  // printf port use uart8
  {
    ch=c;
    HAL_UART_Transmit(&huart6,&ch,1,1000);//????
    return c;
  }
	
void sd_opendir(void)
{		
	uint8_t uu  ;
//**** master mode only & open new dir **************	
   sdcard_mode = MASTER ;
	 strcpy(ss_ch,s_s) ;                // ss_ch =  "/"	
 
#ifdef CT_DX24B  	
	 strcat(ss_ch,s_chvar_24[ch_mode]) ;   // ss_ch = "/xx "	 	
#endif
#ifdef CT_DX224B	
	 strcat(ss_ch,s_chvar_224[ch_mode]) ;   // ss_ch = "/xx "	 	
#endif	

	 strcat(ss_ch,"/ID00") ; // ss_ch = "/xx/ID00"	 
	
	 HAL_GPIO_WritePin(GPIOF, GPIO_PIN_15, GPIO_PIN_SET); // LED ON 

   if(f_opendir(&master_id00,ss_ch) == FR_OK)	// check DIR is "/xx/ID00" ? 						  	
	 {	   
		// open dir sucessful ...
	
		//file_cnt = 100 ;
		if( sdcard_mode == MASTER ) // 只對 master mode 開檔
		{			
     strcpy(s_var , s_empty)  ; // 清空
     strcpy(s_var2 , s_empty) ; //  清空
		 strcpy(ss_ch,s_s) ;                // ss_ch =  "/"	
			
	
#ifdef CT_DX24B  	
	 strcat(ss_ch,s_chvar_24[ch_mode]) ;   // ss_ch = "/xx "	 	
#endif
#ifdef CT_DX224B	
	 strcat(ss_ch,s_chvar_224[ch_mode]) ;   // ss_ch = "/xx "	 	
#endif	


		 strcat(ss_ch,ms_id00) ; // ss_ch = "/xx" + "/ID00/SEG0" 
		
     strcpy(s_var , ss_ch) ; // s_var = "/xx/ID00/SEG0"
		 strcpy(s_var2 , ss_ch) ; // s_var2 = "/xx/ID00/SEG0"
		
// chcek page number
		 pgm_page_cnt = 1 ; 	
		 
			for( uu = 2 ; uu< 10 ; uu++ )
			{ 
				strcpy(s_temp , ss_ch) ; // s_temp = "/xx/ID00/SEG0"
				strcat(strcat(s_temp,s_fvar[10*uu+1]),s_fpp) ;		// have file SEG021.FPP,=> page = 2
																												// have file SEG031.FPP,=> page = 3 ... and so on ...
				if( f_open(&file1,s_temp,FA_READ) == FR_OK )
				{	
					pgm_page_cnt++ ;
					f_close(&file1) ;				
				}	
				else
				{
					f_close(&file1) ;					
					break ;			
				}	
			} 
			strcat(strcat(s_var,s_fvar[file_cnt]),s_noo) ;     // OPEN FILE = SEGxxx.NOO
			strcat(strcat(s_var2,s_fvar[file_cnt]),s_fpp) ;		// OPEN FILE = SEGxxx.FPP
// open *.fpp & read 最大值				   		 
			if( f_open(&file1,s_var2,FA_READ) == FR_OK )
			{ 							  		                    	        
				if( f_lseek(&file1, file_data_base ) !=FR_OK )
				{
						f_close(&file1) ;
						sd_error_flag = 2 ;
						pic_state_next = 2 ;									
						return ;					
				}	 // file1( SEGXXX.FPP) 指針設定		
				if( f_read(&file1, buffer1 ,0x04, &rd1)!= FR_OK )
        {
						f_close(&file1) ;
						sd_error_flag = 2 ;
						pic_state_next = 2 ;
						return ;																				
				} ; // file1 先讀出pic_max 值,同時file1 指針設定成0x104
				pic_max = buffer1[0] + (buffer1[1]<<8) + (buffer1[2]<<16 ) + (buffer1[3]<<24);	
				sd_error_flag = 0 ;
// test code open ok test pin on!
				HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_SET); // Lora_m0  ON			
			}
			else
			{		        
				f_close(&file1) ;
				sd_error_flag = 2 ;
  			pic_state_next = 2 ;
				return ;
			} 	
		 		 
     //HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET); // LED3 red ON		   
		 
// open *.noo or *.acc file		 
     if( f_open(&file0,s_var,FA_READ) == FR_OK	)						  	
	   {	      
       if(f_lseek(&file0, file_data_base) !=FR_OK )
			 {
						f_close(&file0) ;
						sd_error_flag = 2 ;
						pic_state_next = 2 ;
						return ;										
			 }	;	// file0( SEGXXX.NOO) 指針設定
				 
// test code open ok test pin on!
			 HAL_GPIO_WritePin(GPIOE, GPIO_PIN_9, GPIO_PIN_SET); // Lora_m1  ON					 				 
	   }
	   else
		 {
				f_close(&file0);
				sd_error_flag = 1 ;	
  			pic_state_next = 2 ;	
				return ;
	   }
	 }
		i_ptr = 0x00 ;
		i_max = 0x00 ;
//	file_cnt = 0x00 ;
		ch_ptr = 0x01 ; 	
		pic_cnt = 0x01 ;
		pic_cnt_temp = 0x01 ;
		pic_state_next = 1 ;
		file_busy = 0 ; 					
	} 
  else
	 {
		 // sd card open dir fail...
		// pgm_page_cnt = 0x9 ;		

		 sd_error_flag = 3 ; 	
		 if( next_program > 0x08 ) 
		 {	
			 i_ptr = 0x00 ;
			 i_max = 0x00 ;
			//	file_cnt = 0x00 ;
				ch_ptr = 0x01 ; 	
				pic_cnt = 0x01 ;
				pic_cnt_temp = 0x01 ;
				pic_state_next = 2 ;
			 file_busy = 0 ; 				 
		 }			 
	}	 
//------------------------------------
		
	
}	
	
	
	
	
void sd_init(void)
{
// sd card test ..............
/*
 // if(FATFS_LinkDriver(&SD_Driver, SDPath) != 0)Error_Handler();       		  // sd driver test ....
  if(f_mount(&card1, (TCHAR const*)SDPath, 0) != FR_OK)Error_Handler(); 	// mount sd card object test ....	
	if(f_open(&file0, "STM32.TXT", FA_READ) != FR_OK)Error_Handler();        // open file object test .... 	
	HAL_GPIO_WritePin(GPIOE, GPIO_PIN_8, GPIO_PIN_SET); // Loral m0 ON
	
	if(f_opendir(&master_id00,"/31/ID00")!= FR_OK)Error_Handler(); 	           // open dir object test ..... 	
	f_close(&file0);  																											// close file test .....				
	
	while(1)
	{		
		HAL_GPIO_TogglePin(GPIOF, GPIO_PIN_15);	 // DMX LED ON /off
		HAL_Delay(1000) ;
	}
	//while(1);
*/	
	
	
	
// ===== mount sd card ====================================
	//if(FATFS_LinkDriver(&SD_Driver, SDPath) != 0)Error_Handler();       	// sd driver test .... ( 初始化已有執行了!)	
	
	if(f_mount(&card1, (TCHAR const*)SDPath, 0) != FR_OK)Error_Handler(); 	// mount sd card object test ....			
	sd_opendir(); 
}

//-------------------------------------------------------------------------------------------------------
void sd_decode(void) 
{
  unsigned int j ;	

  pic_state = pic_state_next ;
	
	// 0 : 解碼完成,下一個畫面命令需求等待中
	// 1 : 可以讀取新畫面 
  // 2 : 更新檔案
	// 3 : 更新畫面指標 		
  switch ( pic_state )  
	{			
		case 0 :	  // 等待
		{
			
			
			if( live_enable == 1 )
			{
				live_enable = 0 ;
				f_close(&file0) ;
				f_close(&file1) ;
				
				for ( j = 0 ; j < 12288+4 ; j++ )dmx_buffer[j] = 0x00 ;   // 清除 all display data 
				pic_state_next = 4 ;
			}
			else
			{	 	
//--------------------------------------------------------------------------------------------------------------
// 適用於 Master 機 ,旗標更新處理  

    //HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_14) ; // LED3 red Toogle					
		
		if( (M_3sectx_flag == 1) && (pic_req_flag == 1 ) )	// 立即傳送旗標 或 (定時傳送旗標&畫面需求旗標) 成立時傳送同步信號
    {	
			
			if( ui_control_mode == 0 ) // Master 面板控制模式( pannel mode )
			{
			// 設定下一個畫面狀態,數據資料更新	
			// Master 面板控制模式			
				if( file_int_flag == 1 )
				{
		     	pic_state_next = 2 ;	// 準備更新檔案
					pgm_cnt = digital ;	 // add 102/11/07 test
			 		file_cnt = pgm_cnt ;
 		 	 		pic_cnt = 0x01 ;
					pic_cnt_temp = pic_cnt ;
				}
				else
				{
					
					pic_state_next = 3 ;  // 準備讀取新畫面
					if( pic_cnt > pic_max )
						pic_cnt_temp = 0x01 ;
			    	else			        
						pic_cnt_temp = pic_cnt ;		 
				}
				current_speed = d_10 ;
				bright_data = d_1_temp ;	
				next_speed = current_speed ;
				next_brightness = bright_data ;							
			}			
			// 設定下一個畫面狀態,數據資料更新	
			else if( ( ui_control_mode == 1 ) || ( ui_control_mode == 2 ) )// BLE 模式 
	    {
				if( file_int_flag == 1 )
				{
		     	pic_state_next = 2 ;	// 準備更新檔案
			 		file_cnt = next_program ;
 		 	 		pic_cnt = 0x01 ;
					pic_cnt_temp = pic_cnt ;
				}
				else
				{
					pic_state_next = 3 ;  // 準備讀取新畫面
					if( pic_cnt > pic_max )
						pic_cnt_temp = 0x01 ;
			    else			        
						pic_cnt_temp = pic_cnt ;		 //???
				}
				//next_speed = current_speed ;
				//next_brightness = bright_data ; 
			}

			
			
			
//  清除信息旗標
			file_int_flag = 0x00 ; 			
			M_tx_flag = 0x00 ;
			M_3sectx_flag = 0x00 ;
			pic_req_flag = 0 ;		

		}
//--------------------------------------------------------------------------------------------------------------
// 適用於 Master 機 ,旗標更新處理 
		if( M_tx_flag == 1 )			  // (立即)I + F n1+ P n2n3 + S n4 + B n5     	    
    {
			
			if( ui_control_mode == 0 )  // Master 面板控制模式
			{			
					
			if( file_int_flag == 1 )
			{
		   	pic_state_next = 2 ;	// 準備更新檔案
				pgm_cnt = digital ;	 // add 102/11/07 test
				file_cnt = pgm_cnt ;
 		 		pic_cnt = 0x01 ;
				pic_cnt_temp = pic_cnt ;
			}
			else
			{
				pic_state_next = 3 ;  // 準備讀取新畫面
				if( pic_cnt > pic_max )
					pic_cnt_temp = 0x01 ;
			 	else			        
					pic_cnt_temp = pic_cnt ;		 
			}
			//current_speed = d_10 ;
			//bright_data = d_1_temp ;
		}			
  		// 設定下一個畫面狀態,數據資料更新	
			else if( ( ui_control_mode == 1 )|| ( ui_control_mode == 2 )) // Master BLE 模式 
	    {
				if( file_int_flag == 1)
				{
		     	pic_state_next = 2 ;	// 準備更新檔案
			 		file_cnt = next_program ;
 		 	 		pic_cnt = 0x01 ;
					pic_cnt_temp = pic_cnt ;
				}
				else
				{
					pic_state_next = 3 ;  // 準備讀取新畫面
					if( pic_cnt > pic_max )
						pic_cnt_temp = 0x01 ;
			    else			        
						pic_cnt_temp = pic_cnt ;		 
				}
				//current_speed = next_speed ;
				//bright_data = next_brightness ; 
			}

			
			play_cnt = 0x00 ;           // 讓 Master機,播放的counter同步歸零 
//  清除信息旗標
			M_tx_flag = 0x00 ;
			file_int_flag = 0 ;
			M_3sectx_flag = 0x00 ;
			pic_req_flag = 0 ;

		}
//--------------------------------------------------------------------------------------------------------------
// ?? 適用於一般情況下之畫面更新		  	
		if ( pic_req_flag == 1 ){	// 檢查是否有新畫面讀取需求旗標設立?,如果有 pic_req_flag = 1 ,讀取新的畫面 
		     pic_req_flag = 0 ;
		     pic_state_next = 1 ;	// 準備讀取新畫面
			   //HAL_GPIO_WritePin(GPIOB,GPIO_PIN_14, GPIO_PIN_SET) ;
			   //HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_14) ; // LED3 red Toogle
		}

	}
//--------------------------------------------------------------------------------------------------------------
//          if( sd_error_flag !=0 ){
//		      pic_state_next = 4 ;	//
//		  }	      
	break ;
	
   }  // end case 0 
//================================================================================================================
   case 1 :	 // 讀取新的畫面  		 
   {		
		FRESULT mess ;		 
		if( sd_error_flag == 0 )
		{	  		  
new_sdcmd :	// 新的SD解壓縮命令檢查	
		//if( no_readsdcmd == 0 )
		//{	
			// test only
			HAL_GPIO_WritePin(GPIOE,GPIO_PIN_8, GPIO_PIN_SET) ;
			
			if( i_ptr == i_max ) // buffer empty need to read sd card data !
			{  
				mess = 	f_read(&file0, buffer ,SD_RDBYTE_MAX , &rd) ;			
				if( mess == FR_OK )   // 一次讀取最大為1024 個byte ,放入緩沖區 buffer   
       	{
					i_max = rd ; 	   														  // rd 為實際上一次讀取的byte數目.
					i_ptr = 0x00 ;
				}	
				else // sd error
				{					
					//printf("\nsd error code = %d \n",mess );
					sd_error_flag = 2 ;
					ch_ptr = 0x01 ;        
  				pic_finish = 1 ;
			    f_close(&file0) ;
				  f_close(&file1) ;
				}		
			}
//----------------------------------------------------------------------			
		  if( (buffer[i_ptr]&0xc0) == 0xc0 ) 	                                        //  0xCX + XX + XX ..  not repeat command
		  {	  
				 cnt_80 = 0x01 ;	
			   len = buffer[i_ptr]-0xc0 ;
			   i_ptr++ ;
			   //if( len != 0x00 )	// not repeat command : 非重覆資料 
			   //{	 				     
 				   // read len 個 buffer byte from sd card
					 // write len 個 buffer byte to dmx_buffer 
				   while( len != 0x00 )
				   {
					    if( i_ptr == i_max)
						  {
								mess = f_read(&file0, buffer ,SD_RDBYTE_MAX , &rd) ;
                 if( mess == FR_OK )    
								 {	
									 i_max =  rd  ; 	   
						       i_ptr = 0x00 ;
								 }	 
								 else // sd error
								 {
									 //printf("\nsd error code = %d \n",mess );
									 sd_error_flag = 2 ;
									 ch_ptr = 0x01 ;        
									 pic_finish = 1 ;
									 f_close(&file0) ;
									 f_close(&file1) ;									 
								 }									 									 
					    }
				          				          
							
							if( ( ch_mode <=0x0c ) || ( ch_mode == 15 ) ) // dmx 的應用 ( 可以分8 階 )	
									dmx_buffer[ch_ptr] =(unsigned char)( ((unsigned int)( buffer[i_ptr]*(next_brightness+1)))>>3);
							else	               // 其他水池燈的應用 ( 可以分256 階 )
							    dmx_buffer[ch_ptr] =(unsigned char)( ((unsigned int)( buffer[i_ptr]*(next_brightness+1)))>>8);
							
							  
							  //printf("dmx[%d] = ",ch_ptr);
				        //printf(" %d\n",dmx_buffer[ch_ptr]); 
						  //#endif 

					    i_ptr++ ;
				      ch_ptr++ ;

					    if( ch_ptr == 12288+4 ) // // 2040 or 12288 (***** 一律指定成 12288 106/03/17 )
						  {
						      ch_ptr = 0x01 ;
  		            pic_finish = 1 ;  ;	// 已完成 1 個畫面(picture) 的資料儲存 , 設定 pic_finish = 1 ; 
								
							  	//printf("pic_cnt= %d \n",(unsigned int)pic_cnt);
					        pic_cnt ++ ;	        // 畫面指標pic_cnt 加 1
  							  if(pic_cnt> pic_max) pic_cnt = 0x01 ;							 
					    }
							else if( ch_ptr == 3073 )ch_ptr++ ; // 跳過 DMX_P2 SLOT 0 DATA
							else if( ch_ptr == 6146 )ch_ptr++ ; // 跳過 DMX_P3 SLOT 0 DATA
							else if( ch_ptr == 9219 )ch_ptr++ ; // 跳過 DMX_P4 SLOT 0 DATA
								
				      //i++ ;
					    len-- ;
				   } // end while 
				// }	// end if
				//else
					//{
					//}
				           
		  } // end 0xCX CMD			 			 
//----------------------------------------------------------------------			
		  else if( (buffer[i_ptr]&0x80) == 0x80 )		  //  0x8X + XX repeat command
			{	                                      				 	 
			  len = buffer[i_ptr]-0x80 ;
			  i_ptr++ ;
			  if( len != 0x00 )	// repeat command : 重覆資料 
			  {
					cnt_80 = 0x01 ;
					// read l 個 buffer byte sd card buffer
				  if( i_ptr == i_max )
          {
						mess = f_read(&file0, buffer ,SD_RDBYTE_MAX , &rd) ;
					  if( mess == FR_OK )    
						{	
              i_max =  rd  ; 	   
					    i_ptr = 0x00 ;
						}						
						else // sd error
						{
							//printf("\nsd error code = %d \n",mess );
							sd_error_flag = 2 ;
							ch_ptr = 0x01 ;        
							pic_finish = 1 ;
					    f_close(&file0) ;
							f_close(&file1) ;
						}							
					}
					// write len 個 buffer byte to dmx_buffer 
          while( len != 0x00 )
				  {   				
							if( ( ch_mode <=0x0c ) || ( ch_mode == 15 ) ) // dmx 的應用 ( 可以分8 階 )							
									dmx_buffer[ch_ptr] =(unsigned char)( ((unsigned int)( buffer[i_ptr]*(next_brightness+1)))>>3);
								else	
							    dmx_buffer[ch_ptr] =(unsigned char)( ((unsigned int)( buffer[i_ptr]*(next_brightness+1)))>>8);							//printf("dmx[%d] = ",ch_ptr);
						
							//printf("dmx[%d] = ",ch_ptr);
				      //printf(" %d\n",dmx_buffer[ch_ptr]); 						
						//#endif 
					 
	          ch_ptr++ ;
		        if( ch_ptr == 12288+4 ) // 2040 or 12288 (***** 一律指定成 12288 106/03/17 )
		        {    
							ch_ptr = 0x01 ;
              pic_finish = 1 ;  ;	// 已完成 1 個畫面(picture) 的資料儲存 , 設定 pic_finish = 1 ; 
							
							//printf("pic_cnt= %d \n",(unsigned int)pic_cnt);							
							pic_cnt ++ ;	        // 畫面指標pic_cnt 加 1
					  	if(pic_cnt> pic_max) pic_cnt = 0x01 ;								
						}	
						else if( ch_ptr == 3073 )ch_ptr++ ; // 跳過 DMX_P2 SLOT 0 DATA
						else if( ch_ptr == 6146 )ch_ptr++ ; // 跳過 DMX_P3 SLOT 0 DATA
						else if( ch_ptr == 9219 )ch_ptr++ ; // 跳過 DMX_P4 SLOT 0 DATA			      
  	        len-- ;
		      } // end while 
	        i_ptr++ ;
		    } // end if 
				else	 // len = 0x00          //  0x80 EOP( end of port ) commnad : 表示跳過1 個port ! 101/03/16	
				{
				  //ch_ptr = ((ch_ptr/3073)+1)*3073 ; //2021/12/28 fix to new dmxp  ---> f1
					  ch_ptr = ((ch_ptr/3073)+1)*3073 ; //2022/05/12 fix to for ct-dx24 or ct-dx224 dmx_buffer ch_ptr 

					
					if( ch_ptr ==	12288+4 )  // 2040 or 12288  --> f2
					//if( ch_ptr ==	12288 )  // 2040 or 12288  --> f2 new
					{  
						 cnt_80 = 0x00 ;	  	
						 empty1 = pic_cnt ;
												 
						 //printf("pic_cnt= %d \n",(unsigned int)pic_cnt);
					   pic_cnt ++ ;	        // 畫面指標pic_cnt 加 1
  				   if(pic_cnt> pic_max) 
						 {	 							 
							 pic_cnt = 0x01 ;								 							  
							 empty_pic = 0x00 ;
							 pic_cnt_temp = 0x01 ;
						 } 
						 else
								pic_cnt_temp = pic_cnt ;		 //???

					   ch_ptr = 0x01 ;
					   pic_finish = 1 ;  ;	   // 已完成 1 個畫面(picture) 的資料儲存 , 設定 pic_finish = 1 ;	
						 pic_state_next = 3 ;  // 準備讀取新畫面					 						 
					}
					else if( ch_ptr == 3073 )ch_ptr++ ; // 跳過 DMX_P2 SLOT 0 DATA  --> f3
					//else if( ch_ptr == 3072 )ch_ptr = 3074 ; // 跳過 DMX_P2 SLOT 0 DATA  --> f3
					else if( ch_ptr == 6146 )ch_ptr++ ; // 跳過 DMX_P3 SLOT 0 DATA  --> f4 
					//else if( ch_ptr == 6144 )ch_ptr = 6147 ; // 跳過 DMX_P3 SLOT 0 DATA  --> f4 					
					else if( ch_ptr == 9219 )ch_ptr++ ; // 跳過 DMX_P4 SLOT 0 DATA	--> f5						
					//else if( ch_ptr == 9216 )ch_ptr = 9220 ; // 跳過 DMX_P4 SLOT 0 DATA	--> f5						
			  }					
			}	// end 0x8X CMD
	 	  else 
					if( buffer[i_ptr] == 0x00 )                                              // 0x00 EOF command : 表示是目前的檔案結尾 
//----------------------------------------------------------------------					      			      
          {    
					   if(f_lseek(&file0, file_data_base ) !=FR_OK ){}		            // file 指針重新定成開始位置
// ---------------- 檔案結束執行動作 ------------------------------------------------					   	
							 i_ptr = 0x00 ;
							 i_max = 0x00 ;
							 //UARTprintf("\nEOF !"); 	
 	       			 ch_ptr = 0x01 ;      // dmx_buffer 的channel指標重新開始
							 
							 //HAL_GPIO_WritePin(GPIOB,GPIO_PIN_14, GPIO_PIN_SET) ;
			    }	   // end 0x00 CMD			  				 
					
	        else // 指標add command : 表示 port data 由目前的指標加 n 個byte ( 最大為 126 = 0x7e )	
//----------------------------------------------------------------------					          				
		      {
						cnt_80 = 0x01 ;	
						ch_ptr = ch_ptr+ buffer[i_ptr] ; 
						i_ptr++ ;
						if( ch_ptr == 12288+4 ) // fix to 12288
						{ 	
							ch_ptr = 0x01 ;         // 不應該會大於此值才對
							pic_finish = 1 ;		 // 已完成 1 個畫面(picture) 的資料儲存 , 設定 pic_finish = 1 
							
						  //HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_14) ; // LED3 red Toogle	
							
							
							//printf("pic_cnt= %d \n",(unsigned int)pic_cnt);
							pic_cnt ++ ;	        // 畫面指標pic_cnt 加 1
							
							if(pic_cnt> pic_max) pic_cnt = 0x01 ;															     
						}
					 	     //i++ ;		     	    					
			     }						  
// decode_end :
// ---------------- 此處為每一個SD解碼命令處理結束 ------------------------------------------------
// 適用於 Master 機 ,旗標更新處理  

// 暫時關閉
/*					 
	if( M_tx_flag == 1 )			  // (立即)I + F n1 + P n2n3 + S n4 + B n5     	    
	{
		// 設定下一個畫面狀態,數據資料更新	
		if( ui_control_mode == 0 )   // Master  面板控制 
		{
			if( file_int_flag == 1 )
			{
		   	pic_state_next = 2 ;	// 準備更新檔案
				pgm_cnt = digital ;	 // add 102/11/07 test
		 		file_cnt = digital ;
 		 		pic_cnt = 0x01 ;
				pic_cnt_temp = pic_cnt ;
			}
			else
			{
				pic_state_next = 3 ;  // 準備讀取新畫面
				if( pic_cnt > pic_max )
					pic_cnt_temp = 0x01 ;
		   	else			        
					pic_cnt_temp = pic_cnt ;		 
			}
			current_speed = d_10 ;
			bright_data = d_1_temp ;
			next_speed = current_speed ;
			next_brightness = bright_data ;
		}
		else if( ( ui_control_mode == 1 ) || ( ui_control_mode == 2 ) )// (BLE  or UI 模式) 
	  {
			if( file_int_flag == 1 )
			{
		  	pic_state_next = 2 ;	// 準備更新檔案
			 	file_cnt = next_program ;
 		 	 	pic_cnt = 0x01 ;
				pic_cnt_temp = pic_cnt ;				
			}
			else
			{
				pic_state_next = 3 ;  // 準備讀取新畫面
				if( pic_cnt > pic_max )
					pic_cnt_temp = 0x01 ;
			 	else			        
					pic_cnt_temp = pic_cnt ;		 //???
			}
			//next_speed = current_speed  ;
			//next_brightness = bright_data  ; 
		}

			
   	play_cnt = 0x00 ;           // 讓master機,播放的counter同步歸零 
		
		//  清除信息旗標
		M_tx_flag = 0x00 ;
		file_int_flag = 0 ;
		M_3sectx_flag = 0x00 ;
		pic_req_flag = 0 ;

		goto exit_new_sdcmd ;
	}
*/
	

//-------------------------------------------------------------------------------------------------------------

//-------------------------------------------------------------------------------------------------------------
	if ( pic_finish != 1  )goto  new_sdcmd ; // 尚未完成一個畫面的解碼
	if( sd_error_flag == 0 ) pic_state_next = 0 ; // 表示已完成1個畫面解碼,進入等待狀態

//-------------------------------------------------------------------------------------------------------------------
  }
	else  // when sd_error ! = 0 
	{			
 		//printf("\nSd read error !");  
  	pic_state_next = 2 ;	// 準備更新檔案
	 	file_cnt = next_program ;
 	 	pic_cnt = 0x01 ;
		pic_cnt_temp = pic_cnt ;		
	}

	
	
exit_new_sdcmd:	
	// test only
	HAL_GPIO_WritePin(GPIOE,GPIO_PIN_8, GPIO_PIN_RESET) ;	
//exit_new_sdcmd:	
    pic_finish = 0 ;	// 結束此畫面必需要清除
 // print uart1 tx message 
//		UARTprintf("\nNext pic_cnt is %d .",pic_cnt);  
	break ;
  }  // end case1

//================================================================================================================
  case 2 :  //2( 更新檔案 )
  {
    file_busy = 1 ;
		if( sd_error_flag == 0 )
		{
	    f_close(&file0) ;
	    f_close(&file1) ;
		}
// 	新增清屏的動作	102/08/22	
		for ( j = 0 ; j < 12288+4 ; j++ )dmx_buffer[j] = 0x00 ;   // 清空dmx 記憶體所有資料

		
 // 	if( sd_error_flag == 3 ) //  no sd card case
//		{		
		 // sd card open dir fail...
		// pgm_page_cnt = 0x9 ;		
/*
		 //sd_error_flag = 3 ; 	
		 if( next_program > 0x08 ) 
		 {
			 program = 0x08 ;
			 next_program = 0x08 ;
		   load_pgm();
		   ram2eeprom();	
			 i_ptr = 0x00 ;
			 i_max = 0x00 ;
			//	file_cnt = 0x00 ;
				ch_ptr = 0x01 ; 	
				pic_cnt = 0x01 ;
				pic_cnt_temp = 0x01 ;
				pic_state_next = 2 ;
			 file_busy = 0 ; 				 
		 }			 
		}
		else // sd_error_flag = 1 or 2
		{	
			sd_error_flag = 0 ;
*/			
			strcpy(s_var , s_empty) ;	// 清空字串
			strcpy(s_var2 , s_empty) ;	// 清空字串

			// 開檔字串設定
			if( sdcard_mode == MASTER )
			{
        strcpy(ss_ch ,s_s );        // ss_ch =  "/" 

#ifdef CT_DX24B  	
	 strcat(ss_ch,s_chvar_24[ch_mode]) ;   // ss_ch = "/xx "	 	
#endif
#ifdef CT_DX224B	
	 strcat(ss_ch,s_chvar_224[ch_mode]) ;   // ss_ch = "/xx "	 	
#endif					

			
        strcpy(s_var1 , ms_id00) ;  // s_var1 = "/ID00/SEG0"
			  strcat(ss_ch,s_var1) ;      // ss_ch =  "/xx/ID00/SEG0"
			  strcpy(s_var2 , ss_ch) ;    // s_var2 = "/xx/ID00/SEG0"
			}

			strcat(s_var2,s_fvar[file_cnt]) ;// var2 = "/00/ID0y/SEG0"+"xx""	
			strcpy(s_var,s_var2) ;           // var  = "/00/ID0y/SEG0xx"  		 

			strcat(s_var2,s_fpp) ;		 	     // var2 = "/00/ID0y/SEG0xx" + ".FPP"	 
			strcat(s_var,s_noo) ;            // var  = "/00/ID0y/SEG0xx" + ".NOO"	

			s_var[19] ='\0' ;
			s_var2[19] ='\0' ;

		   
// open new *.fpp 
			if( f_open(&file1,s_var2,FA_OPEN_EXISTING | FA_READ) == FR_OK)  //  is *.fpp ?
			{	
					if( f_lseek(&file1, 0x100 ) !=FR_OK )
					{
						f_close(&file1) ;
						sd_error_flag = 2 ;
						pic_state_next = 0 ;	// 準備更新檔案
						file_int_flag = 1 ;
						file_cnt = next_program ;
						pic_cnt = 0x01 ;
						pic_cnt_temp = pic_cnt ;						
						goto end_state2;					}	; 			   // file1 指針指向 pic_max 值		   		   						  		                           
			}
			else	 
			{
				f_close(&file1);
				sd_error_flag = 2 ;
				pic_state_next = 0 ;	// 準備更新檔案
				file_int_flag = 1 ;
				file_cnt = next_program ;
				pic_cnt = 0x01 ;
				pic_cnt_temp = pic_cnt ;						
				goto end_state2;
			}
			sd_error_flag = 0 ;		
			
// open new *.noo file
			if( (f_open(&file0,s_var,FA_READ) == FR_OK))		        // is *.noo ?  		   						  	
			{
					if (f_lseek(&file0, file_data_base) !=FR_OK )
					{
						f_close(&file0) ;
						sd_error_flag = 2 ;
						pic_state_next = 0 ;	// 準備更新檔案
						file_int_flag = 1 ;
						file_cnt = next_program ;
						pic_cnt = 0x01 ;
						pic_cnt_temp = pic_cnt ;						
						goto end_state2;			
					}	;	  // file0 指針設定
			}
			else
			{
				f_close(&file0);
				sd_error_flag = 1 ;
				pic_state_next = 0 ;	// 準備更新檔案
				file_int_flag = 1 ;
				file_cnt = next_program ;
				pic_cnt = 0x01 ;
				pic_cnt_temp = pic_cnt ;						
				goto end_state2;		
			}
			sd_error_flag = 0 ;

			
			if( f_read(&file1, buffer1 ,0x04, &rd1)!= FR_OK )
			{
						f_close(&file1) ;
						sd_error_flag = 2 ;
						pic_state_next = 0 ;	// 準備更新檔案
						file_int_flag = 1 ;						
						file_cnt = next_program ;
						pic_cnt = 0x01 ;
						pic_cnt_temp = pic_cnt ;						
						goto end_state2;					
				} ; // file1 先讀出pic_max 值,同時file1 指針設定成0x104	
				sd_error_flag = 0 ;					
				pic_max = buffer1[0] + (buffer1[1]<<8) + (buffer1[2]<<16 ) + (buffer1[3]<<24);	

		
			i_ptr = 0x00 ;
			i_max = 0x00 ;
			ch_ptr = 0x01 ;             // dmx_buffer 的channel指標重新開始

			pic_state_next = 1 ;		   // 準備讀取新畫面
			pic_cnt = 0x01 ;
			pic_cnt_temp = pic_cnt ;
							
			file_busy = 0 ;
		
			if( (M_tx_flag == 1 )&& (ui_control_mode == 0) )
			{			
					current_speed = d_10 ;
					bright_data = d_1_temp ;			
					M_tx_flag = 0 ;
			}	
			else if( (M_tx_flag == 1 )&& ( (ui_control_mode == 1) || (ui_control_mode == 2) ) )		
			{
					//next_speed = speed ;
					//next_brightness = brightness   ;			
					M_tx_flag = 0 ;			
			}	
			
end_state2:						
		break ;
	}	// end case 2	
//================================================================================================================
	case 3 :  //3( 更新指標 ) //限於 SEG000 
	{		   		   
	   if( f_lseek(&file1, ((pic_cnt_temp<<2) + 0x104) ) != FR_OK ){}	; // file1 指針重新定義 : 畫面位址在檔案file1 的4倍數
	   if( f_read(&file1, buffer1 ,0x04, &rd1) != FR_OK ){} ;
	   f_ptr = buffer1[0] + (buffer1[1]<<8) + (buffer1[2]<<16) + (buffer1[3]<<24) ;
		   
	   if (f_lseek(&file0,f_ptr) !=FR_OK ){};	// file0 指針重新定義成新檔案開始位置   ( 1~ MAX )
	   //UARTprintf("\nChange to %d picture.",pic_cnt_temp);
	   i_ptr = 0x00 ;
	   i_max = 0x00 ;
   	 ch_ptr = 0x01 ;      	  // dmx_buffer 的channel指標重新開始
	   pic_state_next = 1 ;		  // 準備讀取新畫面

		 if( (M_tx_flag == 1 )&& (ui_control_mode == 0) )
		 {			
				current_speed = d_10 ;
				bright_data = d_1_temp ;			
				M_tx_flag = 0 ;
			  next_speed = current_speed ;
			  next_brightness = bright_data ;			 
		 }
			 
	   break ;
	}	// end case 3	
//================================================================================================================
//================================================================================================================
  default :
  {
    break ;
  }
 }// end switch 
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{	

}
	


void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	GPIO_InitTypeDef GPIO_InitStruct;
	uint16_t rr ;
	
	
// tim14	
  if (htim->Instance == htim14.Instance) // 2.08ms 累加超過播放速度則產生進行下一個畫面資料需求(pic_req_flag = 1)	
  {
		play_cnt ++ ;	  
		static_dim_flag = 0x01 ;	

		
		
			//HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_14) ; // LED3 red Toogle			
		if( play_cnt >= dmx_play_speed[next_speed] )
		{
			play_cnt = 0 ;
			pic_req_flag  = 1	;	// 新畫面需求旗標設立  
					//HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_14) ; // LED3 red Toogle
		}		

				dmx_timer_cnt ++ ;
				if( dmx_timer_cnt == T0_NUM ) // 每 30 hz 產生 dmx T0 中斷
				{	 
					
					//HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14|GPIO_PIN_7, GPIO_PIN_RESET);
						
					if( output_enable == 0 )
						if( ch_mode > CH_5 )
							HAL_GPIO_WritePin(GPIOF, GPIO_PIN_15, GPIO_PIN_SET); // PF15 = 1 ,dmx led = 1	
						else
							HAL_GPIO_WritePin(GPIOF, GPIO_PIN_15, GPIO_PIN_RESET); // PF15 = 0 ,dmx led = 0						
					else
						HAL_GPIO_TogglePin(GPIOF, GPIO_PIN_15) ; //  dmx LED	flash
					
					dmx_timer_cnt = 0x00 ;

//--tim14 task2-2 start new break 88us  ------------------------------------------------------------------	 
	if( (output_enable == 1) || ( (output_enable == 0)&& (( identify == 1 )|| (debug_flag == 1 )) ) )
	{    
		// enable timer13 ( delay 88us )
		HAL_TIM_Base_Start_IT(&htim13);
				 
		// DMX1 BREAK 88 US		( usart3 )		
		GPIO_InitStruct.Pin = GPIO_PIN_10;
		GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP; 
		GPIO_InitStruct.Pull = GPIO_PULLUP;
		GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH ;
		HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET); // PB10 = 0 ( USART3_TX AS IO PIN )		

		// DMX2 BREAK 88 US		( uart7 )		
		GPIO_InitStruct.Pin = GPIO_PIN_7;
		GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP; 
		GPIO_InitStruct.Pull = GPIO_PULLUP;
		GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH ;
		HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);
		HAL_GPIO_WritePin(GPIOF, GPIO_PIN_7, GPIO_PIN_RESET); // PF7 = 0 ( UART7_TX AS IO PIN )		
						
		// DMX3,4 BREAK 88 US  ( uart1 ) ( uart2 )
		GPIO_InitStruct.Pin = GPIO_PIN_2|GPIO_PIN_9;
		GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP; 
		GPIO_InitStruct.Pull = GPIO_PULLUP;
		GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH ;
		HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);				
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2|GPIO_PIN_9, GPIO_PIN_RESET); // PA9/PA2 = 0 ( UART4_TX AS IO PIN )					
		
}
//--tim14 task2-2 end new break start ------------------------------------------------------------------	 
//- tim14 task2-3 start read switch or key ( 0.6 sec read one time )-----------------------------------	 
	 if( ui_control_mode == 0 )	 // pannel mode 
	 {
		 // 保留暫時沒有作用	
	 }		
	 else if( ui_control_mode == 1 ) // BLE pannel mode
	 {
			//---   只讀mode數字開關  ------------------------------
			if( sw_cnt < 15 )sw_cnt ++ ;
		 
			else
				
			{ 
				sw_cnt = 0x00 ;	 // 20x33.33ms = 666.6ms read sw 1 time !								
									
// PB digital switch read
				// dmx personality switch read 	
				
//LLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLLL				
		   HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_SET); // PB4 = 1
		   delayUS(8);// delay 2.6us 				
			ch_mode_temp1[ch_mode_temp1_cnt] = (uint8_t)( (GPIOB->IDR & 0x000f) ) ;
		   HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_RESET); // PB4 = 0
			 GPIOD->IDR	= GPIOB->IDR & 0xfff0 ;												
//		   delayUS(8);		
				
      if( ch_mode_temp1_cnt >=0x02 )		
			{
				if( (ch_mode_temp1[0] == ch_mode_temp1[1]) && (ch_mode_temp1[1] == ch_mode_temp1[2]) ) // 連續3次相同
				{
					ch_mode_temp = ch_mode_temp1[0] ;
					if(ch_mode != ch_mode_temp )
					{	
						ble_rename_flag = 1 ;						
							
					}	
				}	
				ch_mode_temp1_cnt = 0x00 ;				
			}
			else
				ch_mode_temp1_cnt++ ;
				
			}
			// file read from BLE cmd  
			
// check password reset key is press on ?				
		if( (GPIOF->IDR & 0x0800)  != 0x0800 ) // if PTF11 = 0 have a key , reset passward					
		{
			device_pw[0] = default_pw[0] ;	
			device_pw[1] = default_pw[1] ;	
			device_pw[2] = default_pw[2] ;	
			device_pw[3] = default_pw[3] ;						
		}								
   }	
	 else if( ui_control_mode == 2 )// UI cmd mode
   {
     // 保留暫時沒有作用		 
	 }
	 
// tim14 end task2-3 end read sw ( pannel mode or BLE mode )	 
//-------------------------------------------------------------------------------	 
					 

								
	} // tim14 task2-4 end  
} // end tim14
	
	
// tim13
	if (htim->Instance == htim13.Instance) // for 88us COUNTER
  {    
			HAL_TIM_Base_Stop(&htim13);
			HAL_TIM_Base_Start_IT(&htim12);  //DMX MAB 12us
		
   		//HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14|GPIO_PIN_7, GPIO_PIN_SET);		
		
		// config as uart3 ( P1 )
			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_SET); // PB10 = 1 ( USART3_TX AS IO PIN )		
			GPIO_InitStruct.Pin = GPIO_PIN_10;
			GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
			GPIO_InitStruct.Pull = GPIO_PULLUP;
			GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH ;
		  GPIO_InitStruct.Alternate = GPIO_AF7_USART3 ;
			HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
	
			// config as uart7 ( P2 ) 
			HAL_GPIO_WritePin(GPIOF, GPIO_PIN_7, GPIO_PIN_SET); // PF7 = 1 ( USART7_TX AS IO PIN )		
			GPIO_InitStruct.Pin = GPIO_PIN_7;
			GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
			GPIO_InitStruct.Pull = GPIO_PULLUP;
			GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH ;
			GPIO_InitStruct.Alternate = GPIO_AF8_UART7;
			HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);
		
			// config as uart1 ( P3 ) 
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_9, GPIO_PIN_SET); // PA9 = 1 ( USART1_TX AS IO PIN )		
			GPIO_InitStruct.Pin = GPIO_PIN_9;
			GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
			GPIO_InitStruct.Pull = GPIO_PULLUP;
			GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH ;
			GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
			HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
			
			// config as uart2 ( P4 ) 
			HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET); // PA2 = 1 ( USART2_TX AS IO PIN )		
			GPIO_InitStruct.Pin = GPIO_PIN_2;
			GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
			GPIO_InitStruct.Pull = GPIO_PULLUP;
			GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH ;
			GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
			HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);		
							 
	}	

// tim12	
	if (htim->Instance == htim12.Instance) // for 12 us 
  {
		HAL_TIM_Base_Stop(&htim12);
		
		onesec_cnt ++ ;	

		// enable timer12 ( delay 12us ) 
		//HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14|GPIO_PIN_7, GPIO_PIN_RESET);
	
      // need delay some time 12us or 3 us ?		

			if( identify == 1 )	// BLE identify = 1
			{		
				// force relay on				 
				HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_SET); // PF14 = 1 	,// Relay ctrl on					
				
				if( ( id_cnt == 1 ) ||( id_cnt == 2 ) || ( id_cnt == 4 ) ||( id_cnt == 6 ) ) 
				{ // output = 1 
					if( ch_mode == 0 ) // non-dmx( dim mode )
					{	
						if( id_cnt == 1 )
						{	
							HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, tabel_10v_1[7][next_w_pwm] ) ;	
						}	
						else
							HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, tabel_10v_1[7][255] ) ;	
						
						HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_RESET) ;  //  PTF13 = 0 ,0_10V CTRL = 0 	
#ifdef CT_DX24B						
						HAL_UART_Transmit_DMA(&huart7,(uint8_t *)(&allon[3072*1+1]), 513);  // DMX512_P2 							
						HAL_UART_Transmit_DMA(&huart1,(uint8_t *)(&allon[3072*2+2]), 513);  // DMX512_P3 							
						HAL_UART_Transmit_DMA(&huart2,(uint8_t *)(&allon[3072*3+3]), 513);  // DMX512_P4 													
#endif
#ifdef CT_DX224B						
						HAL_UART_Transmit_DMA(&huart7,(uint8_t *)(&allon[3072*1+1]), 3073);  // 6DMX512_P2 							
						HAL_UART_Transmit_DMA(&huart1,(uint8_t *)(&allon[3072*2+2]), 3073);  // 6DMX512_P3 							
						HAL_UART_Transmit_DMA(&huart2,(uint8_t *)(&allon[3072*3+3]), 3073);  // 6DMX512_P4 													
#endif						
					}	
					else 	if( (( ch_mode <= CH_5 ) && ( ch_mode > 0 )) || ( ch_mode == 15 ) ) // dmx512
					{										
#ifdef CT_DX24B						
						HAL_UART_Transmit_DMA(&huart3,(uint8_t *)(&allon[0]), 513);  				// DMX512_P1 							
						HAL_UART_Transmit_DMA(&huart7,(uint8_t *)(&allon[3072*1+1]), 513);  // DMX512_P2 							
						HAL_UART_Transmit_DMA(&huart1,(uint8_t *)(&allon[3072*2+2]), 513);  // DMX512_P3 							
						HAL_UART_Transmit_DMA(&huart2,(uint8_t *)(&allon[3072*3+3]), 513);  // DMX512_P4 													
#endif
#ifdef CT_DX224B						
						HAL_UART_Transmit_DMA(&huart3,(uint8_t *)(&allon[0]), 3073);  			 // 6DMX512_P1 							
						HAL_UART_Transmit_DMA(&huart7,(uint8_t *)(&allon[3072*1+1]), 3073);  // 6DMX512_P2 							
						HAL_UART_Transmit_DMA(&huart1,(uint8_t *)(&allon[3072*2+2]), 3073);  // 6DMX512_P3 							
						HAL_UART_Transmit_DMA(&huart2,(uint8_t *)(&allon[3072*3+3]), 3073);  // 6DMX512_P4 													
#endif					
					}												
				}
				else // output = 0 
				{	
					if( ch_mode == 0 ) // non-dmx( dim mode )
					{																									
						HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, tabel_10v_1[7][0]);		//tabel_10v_1[7][0] ) ;								
						HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_SET) ;  //  PTF13 = 1 ,0_10V CTRL = 1 
#ifdef CT_DX24B						
						HAL_UART_Transmit_DMA(&huart7,(uint8_t *)(&zero[3072*1+1]), 513);  // DMX512_P2 							
						HAL_UART_Transmit_DMA(&huart1,(uint8_t *)(&zero[3072*2+2]), 513);  // DMX512_P3 							
						HAL_UART_Transmit_DMA(&huart2,(uint8_t *)(&zero[3072*3+3]), 513);  // DMX512_P4 																			
#endif
#ifdef CT_DX224B						
						HAL_UART_Transmit_DMA(&huart7,(uint8_t *)(&zero[3072*1+1]), 3073);  // 6DMX512_P2 							
						HAL_UART_Transmit_DMA(&huart1,(uint8_t *)(&zero[3072*2+2]), 3073);  // 6DMX512_P3 							
						HAL_UART_Transmit_DMA(&huart2,(uint8_t *)(&zero[3072*3+3]), 3073);  // 6DMX512_P4 																			
#endif		
					}	
					else 	if( (( ch_mode <= CH_5 ) && ( ch_mode > 0 )) || ( ch_mode == 15 ) ) // dmx512
					{
#ifdef CT_DX24B						
						HAL_UART_Transmit_DMA(&huart3,(uint8_t *)(&zero[0]), 513);  			 // DMX512_P1 							
						HAL_UART_Transmit_DMA(&huart7,(uint8_t *)(&zero[3072*1+1]), 513);  // DMX512_P2 							
						HAL_UART_Transmit_DMA(&huart1,(uint8_t *)(&zero[3072*2+2]), 513);  // DMX512_P3 							
						HAL_UART_Transmit_DMA(&huart2,(uint8_t *)(&zero[3072*3+3]), 513);  // DMX512_P4 																			
#endif
#ifdef CT_DX224B						
						HAL_UART_Transmit_DMA(&huart3,(uint8_t *)(&zero[0]), 3073);  			  // 6DMX512_P1 							
						HAL_UART_Transmit_DMA(&huart7,(uint8_t *)(&zero[3072*1+1]), 3073);  // 6DMX512_P2 							
						HAL_UART_Transmit_DMA(&huart1,(uint8_t *)(&zero[3072*2+2]), 3073);  // 6DMX512_P3 							
						HAL_UART_Transmit_DMA(&huart2,(uint8_t *)(&zero[3072*3+3]), 3073);  // 6DMX512_P4 																			
#endif						
					}	
				}		
				
				if(  onesec_cnt >= 15 )  // here is 1 sec 
				{	
					onesec_cnt = 0x00 ;					

					id_cnt-- ;
					if( id_cnt ==0 )
					{	
						identify = 0 ;
						if( manual_flag == 0 ) // if mode = !M000 then relay off
						{
							// Relay ctrl off 
							HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_RESET); // PF14 = 0 ,relay off						
						}		
					}	
				 }						
			} // end of BLE identify = 1 action
			else if( identify == 0 )
			{	
				if( output_enable == 1 ) // switch on , send dmx data ,otherwise no send dmx data
				{	
					// normal dmx data output here !
					if( ch_mode == 0 )
					{	
						/*
						HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, tabel_10v_1[next_brightness][dmx_buffer[1]] ) ;					
						if( dmx_buffer[1] == 0 )
							HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_SET) ;  //  PTF13 = 1 ,0_10V CTRL = 1 
						else	
							HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_RESET) ;  //  PTF13 = 0 ,0_10V CTRL = 0 
							*/	
#ifdef CT_DX24B	
						HAL_UART_Transmit_DMA(&huart3,(uint8_t *)(&dmx_buffer[0]), 513)       ;  // DMX512_P1 													
						HAL_UART_Transmit_DMA(&huart7,(uint8_t *)(&dmx_buffer[3072*1+1]), 513);  // DMX512_P2 							
						HAL_UART_Transmit_DMA(&huart1,(uint8_t *)(&dmx_buffer[3072*2+2]), 513);  // DMX512_P3 							
						HAL_UART_Transmit_DMA(&huart2,(uint8_t *)(&dmx_buffer[3072*3+3]), 513);  // DMX512_P4 																									
#endif
#ifdef CT_DX224B	
						HAL_UART_Transmit_DMA(&huart3,(uint8_t *)(&dmx_buffer[0]), 3073)       ;  // 6DMX512_P1 																			
						HAL_UART_Transmit_DMA(&huart7,(uint8_t *)(&dmx_buffer[3072*1+1]), 3073);  // 6DMX512_P2 							
						HAL_UART_Transmit_DMA(&huart1,(uint8_t *)(&dmx_buffer[3072*2+2]), 3073);  // 6DMX512_P3 							
						HAL_UART_Transmit_DMA(&huart2,(uint8_t *)(&dmx_buffer[3072*3+3]), 3073);  // 6DMX512_P4 																									
#endif											
					}	
					else if( (( ch_mode <= CH_5 ) && ( ch_mode > 0 )) || ( ch_mode == 15 )  ) // dmx output /UI mode dmx output 
					{	
#ifdef CT_DX24B						
						HAL_UART_Transmit_DMA(&huart3,(uint8_t *)(&dmx_buffer[0]), 513);  			 // DMX512_P1 													
						HAL_UART_Transmit_DMA(&huart7,(uint8_t *)(&dmx_buffer[3072*1+1]), 513);  // DMX512_P2 							
						HAL_UART_Transmit_DMA(&huart1,(uint8_t *)(&dmx_buffer[3072*2+2]), 513);  // DMX512_P3 							
						HAL_UART_Transmit_DMA(&huart2,(uint8_t *)(&dmx_buffer[3072*3+3]), 513);  // DMX512_P4 																									
#endif
#ifdef CT_DX224B						
						HAL_UART_Transmit_DMA(&huart3,(uint8_t *)(&dmx_buffer[0]), 3073);         // 6DMX512_P1 							
						HAL_UART_Transmit_DMA(&huart7,(uint8_t *)(&dmx_buffer[3072*1+1]), 3073);  // 6DMX512_P2 							
						HAL_UART_Transmit_DMA(&huart1,(uint8_t *)(&dmx_buffer[3072*2+2]), 3073);  // 6DMX512_P3 							
						HAL_UART_Transmit_DMA(&huart2,(uint8_t *)(&dmx_buffer[3072*3+3]), 3073);  // 6DMX512_P4 																									
#endif					
					}	

				if(  onesec_cnt >= 15 )  // here is 1 sec ,for UI_99mode all light flash ! 
				{	
					onesec_cnt = 0x00 ;
					if( (debug_state == 0x01) || (debug_state == 0x03)  ) // on/off toggle   // 反向
					{
						if( all_toggle_flag == 1 )
						{
							all_toggle_flag = 0 ;
							for ( rr = 1 ; rr < 12288+4 ; rr++ )
							{ 
								if( (rr != 3073) && (rr != 6146) && (rr != 9219) )dmx_buffer[rr] = dmx_buffer[rr]^0xff ;   // 反向								    
							}	
						}
						else
							all_toggle_flag = 1 ;						
					}
				 }														
				}
				else if( ( output_enable == 0 )&& (debug_flag == 1) )
				{
#ifdef CT_DX24B						
						HAL_UART_Transmit_DMA(&huart3,(uint8_t *)(&dmx_buffer[0]), 513);  			 // DMX512_P1 							
						HAL_UART_Transmit_DMA(&huart7,(uint8_t *)(&dmx_buffer[3072*1+1]), 513);  // DMX512_P2 							
						HAL_UART_Transmit_DMA(&huart1,(uint8_t *)(&dmx_buffer[3072*2+2]), 513);  // DMX512_P3 							
						HAL_UART_Transmit_DMA(&huart2,(uint8_t *)(&dmx_buffer[3072*3+3]), 513);  // DMX512_P4 																									
#endif
#ifdef CT_DX224B						
						HAL_UART_Transmit_DMA(&huart3,(uint8_t *)(&dmx_buffer[0]), 3073);  			  // 6DMX512_P1 							
						HAL_UART_Transmit_DMA(&huart7,(uint8_t *)(&dmx_buffer[3072*1+1]), 3073);  // 6DMX512_P2 							
						HAL_UART_Transmit_DMA(&huart1,(uint8_t *)(&dmx_buffer[3072*2+2]), 3073);  // 6DMX512_P3 							
						HAL_UART_Transmit_DMA(&huart2,(uint8_t *)(&dmx_buffer[3072*3+3]), 3073);  // 6DMX512_P4 																									
#endif					
				}	
			}															
			
		}	
			
//tim1 ( auto mode 處理流程 )
//===================================================================================================
	if (htim->Instance == htim1.Instance) // for 1 sec progress ..
	{
// tim1 task1 :	get new time  & load new program 		
		
		//****// must be ( GetTime + GetDate ) then unlock rtc timer ! 
		if( HAL_RTC_GetTime(&hrtc, &s_time, RTC_FORMAT_BCD) != HAL_OK ) // get time
		{
				Error_Handler(); 
		}
		if( HAL_RTC_GetDate(&hrtc, &s_date, RTC_FORMAT_BCD) != HAL_OK ) // get date
		{
				Error_Handler(); 
		}		
		temp_month = s_date.Month ;	
		temp_date = s_date.Date ;  	
		temp_min1 = ((s_time.Hours>>4)*10 + (s_time.Hours&0xf))*60 + ((s_time.Minutes>>4)*10 + (s_time.Minutes&0xf)) ;	   						
		temp_min2 = ((Auto[2].onhour>>4)*10 + (Auto[2].onhour&0xf))*60 + ((Auto[2].onminute>>4)*10 + (Auto[2].onminute&0xf)) ;
		temp_min3 = ((Auto[2].offhour>>4)*10 + (Auto[2].offhour&0xf))*60 + ((Auto[2].offminute>>4)*10 + (Auto[2].offminute&0xf)) ;	
		
// 重要的修正 start	~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~														
		if(  mode == 01 /*&& (uart2_busy == 0)*/ )
  	{	
			if( ( Auto[2].offmonth > Auto[2].onmonth)  )		// 1.假日設定在同一年不同月份		
			{ 				
				if(				 
    			  	( ( temp_month > Auto[2].onmonth ) || ( ( temp_month == Auto[2].onmonth ) && ( temp_date >=Auto[2].ondate ) ) )  &&  // on 條件
				      ( ( temp_month < Auto[2].offmonth ) ||( ( temp_month == Auto[2].offmonth ) && ( temp_date <= Auto[2].offdate ) ) )  // off 條件				 
				)					
					holiday_checktimer2();
				else
				{				
					if( holiday_flag == 1 ) 
					{		
						autooutput_trig = 1 ;	// on -> off 觸發中
						trig_test = 1 ;
					}	
					holiday_flag = 0 ;																	
				}							
			}
			else if( Auto[2].offmonth < Auto[2].onmonth  ) // 2.假日設定在不同年不同月份
			// 假日 start date & end date 設定在不同年份 
			{			
				if(				 
    			  (	
							( ( temp_month > Auto[2].onmonth ) || ( ( temp_month == Auto[2].onmonth ) && ( temp_date >=Auto[2].ondate ) ) ) &&  // 同一年on 條件
				      ( ( temp_month > Auto[2].offmonth ) ||( ( temp_month == Auto[2].offmonth ) && ( temp_date <= Auto[2].offdate ) ) )	// 同一年off 條件	 
						)
				||
    			  (	
							( ( temp_month < Auto[2].onmonth ) || ( ( temp_month == Auto[2].onmonth ) && ( temp_date >=Auto[2].ondate ) ) )  &&  // 不同一年on 條件
				      ( ( temp_month < Auto[2].offmonth ) ||( ( temp_month == Auto[2].offmonth ) && ( temp_date <= Auto[2].offdate ) ) )  	// 不同一年off 條件				 				
				    )							
				  )
				
					holiday_checktimer2();
				else
				{				
					if( holiday_flag == 1 ) 
					{		
						autooutput_trig = 1 ;	// on -> off 觸發中
						trig_test = 1 ;
					}	
					holiday_flag = 0 ;																	
				}							
				
			}					
			else	if(  (Auto[2].offmonth == Auto[2].onmonth) && (Auto[2].offdate >= Auto[2].ondate) ) // 3.假日設定在同月份,且date off > on 			
			{    // 只有數日是on, 其餘為off
				if(				     			  
						( ( temp_month == Auto[2].onmonth ) && ( temp_date >=Auto[2].ondate )  &&  ( temp_date <= Auto[2].offdate ) )// 同月on 條件
				  )      	
					holiday_checktimer2();
				else
				{				
					if( holiday_flag == 1 ) 
					{		
						autooutput_trig = 1 ;	// on -> off 觸發中
						trig_test = 1 ;
					}	
					holiday_flag = 0 ;																	
				}										
			}
			else	if(  (Auto[2].offmonth == Auto[2].onmonth) && (Auto[2].offdate <= Auto[2].ondate) ) // 4.假日設定在同月份,且date on > off(跨年度)				
			{     // 一年只有數日是off, 其餘為on
				if(				     			  
						( ( temp_month == Auto[2].onmonth ) && ( temp_date >=Auto[2].ondate   ))				
					|| 		
						( ( temp_month == Auto[2].onmonth ) && ( temp_date <= Auto[2].offdate )) 				
					||	
						(
						   ( temp_month != Auto[2].onmonth ) 
						)
				  )      	
					holiday_checktimer2();
				else
				{				
					if( holiday_flag == 1 ) 
					{		
						autooutput_trig = 1 ;	// on -> off 觸發中
						trig_test = 1 ;
					}	
					holiday_flag = 0 ;																	
				}										
			}				
			
// 重要的修正 end	~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~	
			
//2. chcek timer1

		temp_min4 = ((Auto[1].onhour>>4)*10 + (Auto[1].onhour&0xf))*60 + ((Auto[1].onminute>>4)*10 + (Auto[1].onminute&0xf)) ;
		temp_min5 = ((Auto[1].offhour>>4)*10 + (Auto[1].offhour&0xf))*60 + ((Auto[1].offminute>>4)*10 + (Auto[1].offminute&0xf)) ;																				
		
		if( (( temp_min1 >= temp_min4 ) && ( temp_min1 < temp_min5 ) && ( temp_min4 < temp_min5 ) ) // normal t4 < t5
		||  (( temp_min1 >= temp_min4 ) && ( temp_min1 > temp_min5 ) && ( temp_min4 > temp_min5 ) ) // 晚上 24:00 之前 t4 > t5
		||  (( temp_min1 <  temp_min4 ) && ( temp_min1 < temp_min5 ) && ( temp_min4 > temp_min5 ) ) // 半夜 24:00 過後 t4 > t5
		)//  on time <= now time < off time  ( timer1 有效時間 )
		{							
			if( normalday_flag == 0 )
			{	
				autooutput_trig = 1 ;	// off -> on 觸發中 
				//if( holiday_flag == 0 ) 
					// Relay ctrl on 
				//HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_SET); // PF14 = 1 						
			}
			normalday_flag = 1 ;	
		}
		else // not on time , check standard settings ( for on time2'time not match )( timer2 無效時間 )
		{		
				if( normalday_flag == 1 )  
				{		
					autooutput_trig = 1 ;	// on -> off 觸發中
					//if( holiday_flag == 0 ) 
					// Relay ctrl off 
					//HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_RESET); // PF14 = 0 											
					//trig_test = 1 ;
				}	
				normalday_flag = 0 ;							
		}						

//3. chcek mode1_output or not		
	  if( autooutput_trig == 1 ) // 時間判斷的狀況有變化
		{	
			autooutput_trig = 0 ;
												
//			HAL_TIM_Base_Stop_IT(&htim6);	
//			HAL_TIM_Base_Stop_IT(&htim16);	
			mode1_output() ;	// 改變結果
//			HAL_TIM_Base_Start_IT(&htim6);	
//			HAL_TIM_Base_Start_IT(&htim16);					

//===============================================================================================	
/*			
			if( trig_test == 1 )
			{
				trig_test = 0 ;				
				// test code :
				// 在此 trig off 時間 + 23:58 分 ,應該alarm 每一分鐘會動作一次
				// 
				if( HAL_RTC_GetTime(&hrtc, &s_time, RTC_FORMAT_BCD) != HAL_OK ) // get now time
				{
					Error_Handler(); 
				}
				if( HAL_RTC_GetDate(&hrtc, &s_date, RTC_FORMAT_BCD) != HAL_OK ) // get now date
				{
					Error_Handler(); 
				}				

				// update Hours 
				s_time.Hours = s_time.Hours  ;
				// update Minutes  
				if( 	(s_time.Minutes == 0x00) || (s_time.Minutes == 0x01) ) 
				{	
					s_time.Minutes = s_time.Minutes + 0x58  ;	
					if( s_time.Hours == 0 )
					{	
						s_time.Hours = 0x23 ;											
					}	
					else
						s_time.Hours = s_time.Hours -1  ; 
				}	
				else
				{
					s_time.Minutes =  s_time.Minutes - 2 ;					
					if( 	s_time.Hours == 0 )
					{	
						s_time.Hours = 0x23 ;											
					}	
					else
						s_time.Hours = s_time.Hours -1  ; 
				}					
				
				// update Seconds 
				s_time.Seconds = 0x00 ;
    
				if( HAL_RTC_SetTime(&hrtc, &s_time, RTC_FORMAT_BCD) != HAL_OK ) // set new time
				{
					Error_Handler(); 
				}							
			}	 // end trig_test 
*/
//===============================================================================================												
			
		}						
	}	
}// end tim1

// tim7
if (htim->Instance == htim7.Instance) // for 2 sec progress ..
{			
		// check EE_WriteBuf have change ? if yes then write eeprom. 每一秒check一次,排除mode = 0x02(edit mode) 
		//	cmp write_Buf & Ram is equal ?   
		if( ui_control_mode == 1 )
		{	
		 if( ble_cnt == 0x00 )
			 cmpeepromram(); // 有變化才寫入
		 else
			 ble_cnt -- ;
	 }
	 else	if( ui_control_mode == 2 ) 
	 {
		 if( ui_cnt == 0x00 )
		 {  	 
			 ui_control_mode = 1 ; // 看看會不會自動產生ble mode ?
			 ble_rename_flag = 1 ;
			 ch_mode = 0xff ;
		 }	 
		 else
			 ui_cnt -- ;			 
	 }
	
// printf time
/*		
		if( HAL_RTC_GetTime(&hrtc, &s_time, RTC_FORMAT_BCD) != HAL_OK ) // get now time
		{
			Error_Handler(); 
		}
		if( HAL_RTC_GetDate(&hrtc, &s_date, RTC_FORMAT_BCD) != HAL_OK ) // get now date
		{
			Error_Handler(); 
		}				
*/
		
//		printf("\r\nNow time 0x%02X",s_time.Hours) ;
//		printf(" : 0x%02X",s_time.Minutes) ;
//		printf(" : 0x%02X",s_time.Seconds) ;
		
		HAL_IWDG_Refresh(&hiwdg);
		
}
//-------------------------------------------------------------- 	
	
	//sd_decode(); 
}

static void Check_cmd (void)
{
		
		Write_ptr = Write ; // 0..255 
		//if( (Write_ptr != Read) && ( ( Read+UART_BUFFER_SIZE ) != Write_ptr) ) // when not equal means : have data need to process!
		if( Write_ptr != Read ) // when not equal means : have data need to process!	// fix
		{	
			Cpy_cmd() ; 
			Parse_cmd();

			if( error_cmd == 1 ) // fix
			{
				error_cmd = 0x00 ;
				Read = Write ; // cmd 有誤強制指標相同,忽略此次命令
				return ;
			}
			
			ble_cnt = BLECMD_CNT ;
		}
}

static void Check_cmd2 (void) // 人機ui cmd
{
		
		Write2_ptr = Write2 ; // 0..255 
		//if( (Write2_ptr != Read2) && ( ( Read2+UART2_BUFFER_SIZE ) != Write2_ptr) ) // when not equal means : have data need to process!
		if( Write2_ptr != Read2  ) // when not equal means : have data need to process! // fix
		{	
			Cpy_cmd2() ; 
			Parse_cmd2();
			// force Write == Read 
			if( error_cmd2 == 1 ) // fix
			{
				error_cmd2 = 0x00 ;
				Read2 = Write2 ; // cmd 有誤強制指標相同,忽略此次命令
				return ;
			}			
			
		}
}


static void Cpy_cmd (void)  // copy 1 command from Uart_buffer[] to cmd[] ; // 1 command  = !XXXXXXX\0 
{	                          // ble cmd   
	uint8_t rr ;	
	cmd_len = 0 ; // cmd_ptr reset
	
	// 要確定是一個正確的ble cmd data 才會加入cmd[ ] 
	while( (UART_Buffer[Read] != 0x00 ) && ( cmd_len < 21 ) )  // copy Uart_buffer[] to cmd[]
	{     
		cmd[cmd_len] = UART_Buffer[Read] ;  // cmd like : !T20190922113234\0  or !RxxxGxxxBxxxWxxx\0  or ....
// read_ptr + 1		
		Read++ ; 	
		if( Read >= UART_BUFFER_SIZE )Read = 0x00 ;		
// cmd_ptr + 1		
		cmd_len++ ;
	}
	
	if(( cmd_len >= 21 ) || ((UART_Buffer[Read] < 0x0A) && (UART_Buffer[Read] != 0x00) ))
	{	
		error_cmd = 1 ;
		return ;
	}	
	
	// this is for 0x00 ( ble cmd UART_Buffer add last byte for cmd end )
	Read++ ; 	// fix
	if( Read >= UART_BUFFER_SIZE )Read = 0x00 ; // fix
	
	for( rr = cmd_len 	; rr < 21 ; rr++ )cmd[cmd_len] = 0x00 ; // clear other no use uart buffer 
	
}	

static void Cpy_cmd2 (void)  // copy 1 command from Uart_buffer[] to cmd[] ; // 1 command  = !XXXXXXX\0 
{														 // UI 人機 CMD	
	uint8_t rr ;	
	cmd2_len = 0 ;
	
	while( (UART6_Buffer[Read2] >= 0x30) && ( cmd2_len < 6 ) )  // copy Uart2_buffer[] to cmd2[]
	{     
		cmd2[cmd2_len] = UART6_Buffer[Read2] ;  // cmd2 like : SxxxxE  
		Read2++ ; 	
		if( Read2 >= UART6_BUFFER_SIZE )Read2 = 0x00 ;		
		cmd2_len++ ;
	}
	
	Read2++ ; 	// fix
	if( Read2 >= UART6_BUFFER_SIZE )Read2 = 0x00 ; // fix
	for( rr = cmd2_len 	; rr < 21 ; rr++ )cmd2[cmd2_len] = 0x00 ; // clear other no use uart buffer 
	
}


static void Parse_cmd (void) // for bluetooth usart command parse
{
//	GPIO_InitTypeDef GPIO_InitStruct;
	uint8_t temp_cnt ;//temp;
	uint16_t temp_cnt16 ,temp_cnt12,j,k;
	uint16_t temp_pwm,temp_pwm1,temp_pwm2 ,temp_pwm3;
	
	
// follow is APP Set command	.................................

	if( cmd[0] == 0x21 )  //  is "!"  // app set cmd
	{	
		// 一. 送出新的日期和時間值
		if(cmd[1] == 0x54 )  // is cmd "T"?   "!TyyyyMMddHHmmss\0"
		{    			
			if( ui_control_mode == 0 )ui_control_mode = 1 ;  // enter BLE control mode
			// mcu get time					
			// update Year s_date    
			s_date.Year = (cmd[2]-0x30)*0x1000  + (cmd[3]-0x30)*100  + (cmd[4]-0x30)*10 + (cmd[5]-0x30); 
			                 
			// update Moon    
			s_date.Month = (cmd[6]-0x30)*0x10  + (cmd[7]-0x30) ;
			// update Day 
			s_date.Date = (cmd[8]-0x30)*0x10  + (cmd[9]-0x30) ;		
				
			if( HAL_RTC_SetDate(&hrtc, &s_date, RTC_FORMAT_BCD) != HAL_OK )
			{
				Error_Handler(); 
			}					
			// update Hours 
			s_time.Hours = (cmd[10]-0x30)*0x10  + (cmd[11]-0x30) ; 
			// update Minutes    
			s_time.Minutes = (cmd[12]-0x30)*0x10  + (cmd[13]-0x30) ;
			// update Seconds 
			s_time.Seconds = (cmd[14]-0x30)*0x10  + (cmd[15]-0x30) ;
    
			if( HAL_RTC_SetTime(&hrtc, &s_time, RTC_FORMAT_BCD) != HAL_OK )
			{
				Error_Handler(); 
			}	
			
			
			
			// 二.依 mode傳送給app 不同的回應值	  "!M00x\0" or !M01yx\0"				 
			tx_buf[0] = 0x21 ; // !
			tx_buf[1] = 0x4d ; // M
			tx_buf[2] = 0x30 ; // 0
			if( mode == 00 ) // manual mode
			{	
				// 1.mode 
				tx_buf[3] = 0x30 ;
				if( manual_flag == 1 )		
					tx_buf[4] = 0x31 ;  // on  // --> app manual switch on
				else
					tx_buf[4] = 0x30 ;  // off // --> app manual switch off
				tx_buf[5] = 0x00 ;
				HAL_UART_Transmit(&huart4,tx_buf,6,0xffff) ;
				HAL_Delay(60);
			}
			else if( mode == 0x01 )
      {
				// 1. auto mode timer1    
				tx_buf[3] = 0x31 ;  // !M01
				tx_buf[4] = 0x31 ;  // timer1
				if( normalday_sw == 1 )															
					tx_buf[5] = 0x31 ; // on    --> set app timer1 switch on
				else
					tx_buf[5] = 0x30 ; // off		--> set app timer1 switch off				
				tx_buf[6] = 0x00 ;						
				HAL_UART_Transmit(&huart4,tx_buf,7,0xffff) ;
				HAL_Delay(60);
				
				// 2. auto mode timer2
				tx_buf[0] = 0x21 ; // !
				tx_buf[1] = 0x4d ; // M
				tx_buf[2] = 0x30 ; // 0					
				tx_buf[3] = 0x31 ; // 1
				tx_buf[4] = 0x32 ;  // 2
				if( holiday_sw == 1 )															
					tx_buf[5] = 0x31 ; // on    --> set app timer2 switch on ( !M0121\0 )
				else
					tx_buf[5] = 0x30 ; // off		--> set app timer2 switch off	( !M0120\0 )			
				tx_buf[6] = 0x00 ;						
				HAL_UART_Transmit(&huart4,tx_buf,7,0xffff) ;
				HAL_Delay(60);					
			}		
			
			// 三.送出 manual 參數值 
				// 2.manual program  "!Pxx\0" 
			  if( program == 0x08 ) // color ring --> set app color ring 
			  {									
          // if mode = dim-1 ,dmx-1,4dmx-1,24dmx-1 		
					if( (ch_mode ==  CH_0)||(ch_mode == CH_1))// !P08Wwww\0
					{		
						tx_buf[0] = 0x21 ;  // !
						tx_buf[1] = 0x50 ;  // P
						tx_buf[2] = 0x30 ;  // 0	
						tx_buf[3] = 0x38 ;  // 8
						tx_buf[4] = 0x57 ;  // W						
						tx_buf[5] = ((p08_w_pwm/100)+0x030)  ;
						tx_buf[6] = (((p08_w_pwm%100)/10)+0x030)  ; 
						tx_buf[7] = (((p08_w_pwm%100)%10)+0x030) ;				
						tx_buf[8] = 0x00 ;
						HAL_UART_Transmit(&huart4,tx_buf,9,0xffff) ;		
						HAL_Delay(60);	
					}
					// if mode = e104-bt05 ,dmx-3,4dmx-3,24dmx-3 ,
					else if	( ch_mode ==  CH_3 ) // !P08rrrgggbbb\0
					{
						tx_buf[0] = 0x21 ;  // !
						tx_buf[1] = 0x50 ;  // P
						tx_buf[2] = 0x30 ;  // 0	
						tx_buf[3] = 0x38 ;  // 8
						tx_buf[4]  = (( p08_r_pwm/100)+0x030)  ;
						tx_buf[5]  = (((p08_r_pwm%100)/10)+0x030)  ; 
						tx_buf[6]  = (((p08_r_pwm%100)%10)+0x030) ;				
						tx_buf[7]  = (( p08_g_pwm/100)+0x030)  ; 
						tx_buf[8]  = (((p08_g_pwm%100)/10)+0x030)  ; 
						tx_buf[9]  = (((p08_g_pwm%100)%10)+0x030) ;				
						tx_buf[10] = (( p08_b_pwm/100)+0x030)  ; 
						tx_buf[11] = (((p08_b_pwm%100)/10)+0x030)  ;
						tx_buf[12] = (((p08_b_pwm%100)%10)+0x030) ;				
						tx_buf[13] = 0x00 ;
						HAL_UART_Transmit(&huart4,tx_buf,14,0xffff) ;		
						HAL_Delay(60);							
					}						
					// if mode = dmx-2,4dmx-2,24dmx-2 ,
					else if	( ch_mode ==  CH_2 ) // !P08rrrggg000\0
					{
						tx_buf[0] = 0x21 ;  // !
						tx_buf[1] = 0x50 ;  // P
						tx_buf[2] = 0x30 ;  // 0	
						tx_buf[3] = 0x38 ;  // 8
						tx_buf[4] = ((p08_r_pwm/100)+0x030)  ;
						tx_buf[5] = (((p08_r_pwm%100)/10)+0x030)  ; 
						tx_buf[6] = (((p08_r_pwm%100)%10)+0x030) ;				
						tx_buf[7] = ((p08_g_pwm/100)+0x030)  ; 
						tx_buf[8] = (((p08_g_pwm%100)/10)+0x030)  ; 
						tx_buf[9] = (((p08_g_pwm%100)%10)+0x030) ;				
						tx_buf[10] = 0x30  ; 
						tx_buf[11] = 0x30  ; 
						tx_buf[12] = 0x30  ; 			
						tx_buf[13] = 0x00 ;
						HAL_UART_Transmit(&huart4,tx_buf,14,0xffff) ;		
						HAL_Delay(60);	
					}		
					// if mode = dmx-4,4dmx-4,24dmx-4					
					else if	( ch_mode == CH_4 )// !P08rrrgggbbb\0 + !P08Wwww\0
					{
						tx_buf[0] = 0x21 ;  // !
						tx_buf[1] = 0x50 ;  // P
						tx_buf[2] = 0x30 ;  // 0	
						tx_buf[3] = 0x38 ;  // 8
						tx_buf[4]  = (( p08_r_pwm/100)+0x030)  ;
						tx_buf[5]  = (((p08_r_pwm%100)/10)+0x030)  ; 
						tx_buf[6]  = (((p08_r_pwm%100)%10)+0x030) ;				
						tx_buf[7]  = (( p08_g_pwm/100)+0x030)  ; 
						tx_buf[8]  = (((p08_g_pwm%100)/10)+0x030)  ; 
						tx_buf[9]  = (((p08_g_pwm%100)%10)+0x030) ;				
						tx_buf[10] = (( p08_b_pwm/100)+0x030)  ; 
						tx_buf[11] = (((p08_b_pwm%100)/10)+0x030)  ;
						tx_buf[12] = (((p08_b_pwm%100)%10)+0x030) ;				
						tx_buf[13] = 0x00 ;						
						HAL_UART_Transmit(&huart4,tx_buf,14,0xffff) ;		
						HAL_Delay(60);	
						
						tx_buf[0] = 0x21 ;  // !
						tx_buf[1] = 0x50 ;  // P
						tx_buf[2] = 0x30 ;  // 0	
						tx_buf[3] = 0x38 ;  // 8
						tx_buf[4] = 0x57 ;  // W					
						tx_buf[5] = (( p08_w_pwm/100)+0x030)  ;
						tx_buf[6] = (((p08_w_pwm%100)/10)+0x030)  ; 
						tx_buf[7] = (((p08_w_pwm%100)%10)+0x030) ;				
						tx_buf[8] = 0x00 ;
						HAL_UART_Transmit(&huart4,tx_buf,9,0xffff) ;		
						HAL_Delay(60);							
					}		
			  }
				else                        // --> set app manual program
				{			
					tx_buf[0] = 0x21 ;  // !
					tx_buf[1] = 0x50 ;  // P					
					tx_buf[2] = (program/10) + 0x30 ;
					tx_buf[3] = (program%10) + 0x30 ;				
					tx_buf[4] = 0x00 ;
					HAL_UART_Transmit(&huart4,tx_buf,5,0xffff) ;												
					HAL_Delay(60);
				
				}	
					
				// 3.manual brightness	  // --> set app manual brightness 				
				tx_buf[0] = 0x21 ; // !
				tx_buf[1] = 0x58 ; // X 					
				tx_buf[2] = (( brightness/100)+0x30)  ; 
				tx_buf[3] = (((brightness%100)/10)+0x30)  ; 
				tx_buf[4] = (((brightness%100)%10)+0x30) ;
				tx_buf[5] = 0x00 ;
				HAL_UART_Transmit(&huart4,tx_buf,6,0xffff) ;						
				HAL_Delay(60);						
				
				// 4.manual speed					// --> set app manual brightness			
				tx_buf[0] = 0x21 ; // !
				tx_buf[1] = 0x53 ; // S
				tx_buf[2] = (((speed)/10)+0x30)  ;
				tx_buf[3] = (((speed)%10)+0x30) ;
				tx_buf[4] = 0x00 ;
				HAL_UART_Transmit(&huart4,tx_buf,5,0xffff) ;
				HAL_Delay(60);	
				// end manual mode initial		
		  //}		
			//else // auto mode
			//{	

				// 四.送出 auto 參數值				
				// 3.auto program timer1 
				if( Auto[1].pgm == 0x08 ) //  --> set app color ring initial ( !P08rrrgggbbbD01\0 )
				{						
	        // if mode = dim-1 ,dmx-1,4dmx-1,24dmx-1 		
					//if( (ch_mode ==  CH_0)||(ch_mode ==  CH_1)|| (ch_mode ==  CH_1+4 )||(ch_mode ==  CH_1+8) )// !P08WwwwD01\0
					if( (ch_mode ==  CH_0) || (ch_mode ==  CH_1) )// !P08WwwwD01\0
					{		
						tx_buf[0] = 0x21 ;  // ! 
						tx_buf[1] = 0x50 ;  // P
						tx_buf[2] = 0x30 ;  // 0	
						tx_buf[3] = 0x38 ;  // 8	
						tx_buf[4] = 0x57 ;  // W				
						tx_buf[5] = ((Auto[1].w_pwm/100)+0x030)  ;
						tx_buf[6] = (((Auto[1].w_pwm%100)/10)+0x030)  ; 
						tx_buf[7] = (((Auto[1].w_pwm%100)%10)+0x030) ;				
						tx_buf[8] = 0x44 ;  // D
						tx_buf[9] = 0x30 ;  // 0
						tx_buf[10] = 0x31 ;  // 1						
						tx_buf[11] = 0x00 ;
						HAL_UART_Transmit(&huart4,tx_buf,12,0xffff) ;		
						HAL_Delay(60);						
					}					
					// if mode = e104-bt05,dmx-3,4dmx-3,24dmx-3 		
					else if( ch_mode ==  CH_3 )// !P08rrrgggbbbD01\0
					{	
						tx_buf[0] = 0x21 ;  // !
						tx_buf[1] = 0x50 ;  // P
						tx_buf[2] = 0x30 ;  // 0	
						tx_buf[3] = 0x38 ;  // 8																				
						tx_buf[4] = ((Auto[1].r_pwm/100)+0x030)  ;
						tx_buf[5] = (((Auto[1].r_pwm%100)/10)+0x030)  ; 
						tx_buf[6] = (((Auto[1].r_pwm%100)%10)+0x030) ;				
						tx_buf[7] = ((Auto[1].g_pwm/100)+0x030)  ; 
						tx_buf[8] = (((Auto[1].g_pwm%100)/10)+0x030)  ; 
						tx_buf[9] = (((Auto[1].g_pwm%100)%10)+0x030) ;				
						tx_buf[10] = ((Auto[1].b_pwm/100)+0x030)  ; 
						tx_buf[11] = (((Auto[1].b_pwm%100)/10)+0x030)  ;
						tx_buf[12] = (((Auto[1].b_pwm%100)%10)+0x030) ;	
						tx_buf[13] = 0x44 ;  // D
						tx_buf[14] = 0x30 ;  // 0
						tx_buf[15] = 0x31 ;  // 1						
						tx_buf[16] = 0x00 ;
						HAL_UART_Transmit(&huart4,tx_buf,17,0xffff) ;		
						HAL_Delay(60);						
					}					
					// if mode = dmx-2,4dmx-2,24dmx-2 		
					else if( ch_mode ==  CH_2 )// !P08rrrggg000D01\0
					{	
						tx_buf[0] = 0x21 ;  // !
						tx_buf[1] = 0x50 ;  // P
						tx_buf[2] = 0x30 ;  // 0	
						tx_buf[3] = 0x38 ;  // 8																				
						tx_buf[4] = ((Auto[1].r_pwm/100)+0x030)  ;
						tx_buf[5] = (((Auto[1].r_pwm%100)/10)+0x030)  ; 
						tx_buf[6] = (((Auto[1].r_pwm%100)%10)+0x030) ;				
						tx_buf[7] = ((Auto[1].g_pwm/100)+0x030)  ; 
						tx_buf[8] = (((Auto[1].g_pwm%100)/10)+0x030)  ; 
						tx_buf[9] = (((Auto[1].g_pwm%100)%10)+0x030) ;				
						tx_buf[10] = 0x30  ; 
						tx_buf[11] = 0x30  ; 
						tx_buf[12] = 0x30  ; 
						tx_buf[13] = 0x44 ;  // D
						tx_buf[14] = 0x30 ;  // 0
						tx_buf[15] = 0x31 ;  // 1						
						tx_buf[16] = 0x00 ;
						HAL_UART_Transmit(&huart4,tx_buf,17,0xffff) ;		
						HAL_Delay(60);						
					}						
					// if mode = dmx-4,4dmx-4,24dmx-4 		
					else if( ch_mode == CH_4 ) // !P08rrrgggbbbD01\0 + !P08WwwwD01\0 
					{
						tx_buf[0] = 0x21 ;  // !
						tx_buf[1] = 0x50 ;  // P
						tx_buf[2] = 0x30 ;  // 0	
						tx_buf[3] = 0x38 ;  // 8																				
						tx_buf[4] = ((Auto[1].r_pwm/100)+0x030)  ;
						tx_buf[5] = (((Auto[1].r_pwm%100)/10)+0x030)  ; 
						tx_buf[6] = (((Auto[1].r_pwm%100)%10)+0x030) ;				
						tx_buf[7] = ((Auto[1].g_pwm/100)+0x030)  ; 
						tx_buf[8] = (((Auto[1].g_pwm%100)/10)+0x030)  ; 
						tx_buf[9] = (((Auto[1].g_pwm%100)%10)+0x030) ;				
						tx_buf[10] = ((Auto[1].b_pwm/100)+0x030)  ; 
						tx_buf[11] = (((Auto[1].b_pwm%100)/10)+0x030)  ;
						tx_buf[12] = (((Auto[1].b_pwm%100)%10)+0x030) ;	
						tx_buf[13] = 0x44 ;  // D
						tx_buf[14] = 0x30 ;  // 0
						tx_buf[15] = 0x31 ;  // 1						
						tx_buf[16] = 0x00 ;
						HAL_UART_Transmit(&huart4,tx_buf,17,0xffff) ;		
						HAL_Delay(60);
						
						tx_buf[0] = 0x21 ;  // ! 
						tx_buf[1] = 0x50 ;  // P
						tx_buf[2] = 0x30 ;  // 0	
						tx_buf[3] = 0x38 ;  // 8	
						tx_buf[4] = 0x57 ;  // W				
						tx_buf[5] = ((Auto[1].w_pwm/100)+0x030)  ;
						tx_buf[6] = (((Auto[1].w_pwm%100)/10)+0x030)  ; 
						tx_buf[7] = (((Auto[1].w_pwm%100)%10)+0x030) ;				
						tx_buf[8] = 0x44 ;  // D
						tx_buf[9] = 0x30 ;  // 0
						tx_buf[10] = 0x31 ;  // 1						
						tx_buf[11] = 0x00 ;
						HAL_UART_Transmit(&huart4,tx_buf,12,0xffff) ;		
						HAL_Delay(60);						
					}		
				}
				else if( Auto[1].pgm != 0x08 )  //  --> set app auto timer1 program ( !PxxD01\0 )
				{			
					tx_buf[0] = 0x21 ;  // !
					tx_buf[1] = 0x50 ;  // P					
					tx_buf[2] = (Auto[1].pgm/10 ) + 0x30 ;
					tx_buf[3] = (Auto[1].pgm%10 ) + 0x30 ;				
					tx_buf[4] = 0x44 ;  // D
					tx_buf[5] = 0x30 ;  // 0
					tx_buf[6] = 0x31 ;  // 1
					tx_buf[7] = 0x00 ;
					HAL_UART_Transmit(&huart4,tx_buf,8,0xffff) ;												
					HAL_Delay(60);
				}
					
				// 4.auto program timer2 "!PxxD02\0" 
				if( Auto[2].pgm == 0x08 ) // --> set app color ring initial ( !P08rrrgggbbbD02\0 ) 
				{	
	        // if mode = dim-1 ,dmx-1,4dmx-1,24dmx-1 		
					if( (ch_mode ==  CH_0) || (ch_mode ==  CH_1) )// !P08WwwwD02\0
					{	
						tx_buf[0] = 0x21 ;  // ! 
						tx_buf[1] = 0x50 ;  // P
						tx_buf[2] = 0x30 ;  // 0	
						tx_buf[3] = 0x38 ;  // 8	
						tx_buf[4] = 0x57 ;  // W				
						tx_buf[5] = ((Auto[2].w_pwm/100)+0x030)  ;
						tx_buf[6] = (((Auto[2].w_pwm%100)/10)+0x030)  ; 
						tx_buf[7] = (((Auto[2].w_pwm%100)%10)+0x030) ;				
						tx_buf[8] = 0x44 ;  // D
						tx_buf[9] = 0x30 ;  // 0
						tx_buf[10] = 0x32 ;  // 2						
						tx_buf[11] = 0x00 ;
						HAL_UART_Transmit(&huart4,tx_buf,12,0xffff) ;		
						HAL_Delay(60);						
					}					
					// if mode = e104-bt05,dmx-3,4dmx-3,24dmx-3 		
					else if( ch_mode == CH_3 )// !P08rrrgggbbbD02\0
					{	
						tx_buf[0] = 0x21 ;  // ! 
						tx_buf[1] = 0x50 ;  // P
						tx_buf[2] = 0x30 ;  // 0	
						tx_buf[3] = 0x38 ;  // 8													
						tx_buf[4] = ((Auto[2].r_pwm/100)+0x030)  ;
						tx_buf[5] = (((Auto[2].r_pwm%100)/10)+0x030)  ; 
						tx_buf[6] = (((Auto[2].r_pwm%100)%10)+0x030) ;				
						tx_buf[7] = ((Auto[2].g_pwm/100)+0x030)  ; 
						tx_buf[8] = (((Auto[2].g_pwm%100)/10)+0x030)  ; 
						tx_buf[9] = (((Auto[2].g_pwm%100)%10)+0x030) ;				
						tx_buf[10] = ((Auto[2].b_pwm/100)+0x030)  ; 
						tx_buf[11] = (((Auto[2].b_pwm%100)/10)+0x030)  ;
						tx_buf[12] = (((Auto[2].b_pwm%100)%10)+0x030) ;	
						tx_buf[13] = 0x44 ;  // D
						tx_buf[14] = 0x30 ;  // 0
						tx_buf[15] = 0x32 ;  // 2						
						tx_buf[16] = 0x00 ;
						HAL_UART_Transmit(&huart4,tx_buf,17,0xffff) ;		
						HAL_Delay(60);						
					}					
					// if mode = dmx-2,4dmx-2,24dmx-2 		
					else if( (ch_mode == CH_2) || (ch_mode == CH_5) )
					{	
						tx_buf[0] = 0x21 ;  // ! 
						tx_buf[1] = 0x50 ;  // P
						tx_buf[2] = 0x30 ;  // 0	
						tx_buf[3] = 0x38 ;  // 8													
						tx_buf[4] = ((Auto[2].r_pwm/100)+0x030)  ;
						tx_buf[5] = (((Auto[2].r_pwm%100)/10)+0x030)  ; 
						tx_buf[6] = (((Auto[2].r_pwm%100)%10)+0x030) ;				
						tx_buf[7] = ((Auto[2].g_pwm/100)+0x030)  ; 
						tx_buf[8] = (((Auto[2].g_pwm%100)/10)+0x030)  ; 
						tx_buf[9] = (((Auto[2].g_pwm%100)%10)+0x030) ;				
						tx_buf[10] = 0x30 ; 
						tx_buf[11] = 0x30 ;
						tx_buf[12] = 0x30 ;	
						tx_buf[13] = 0x44 ;  // D
						tx_buf[14] = 0x30 ;  // 0
						tx_buf[15] = 0x32 ;  // 2						
						tx_buf[16] = 0x00 ;
						HAL_UART_Transmit(&huart4,tx_buf,17,0xffff) ;		
						HAL_Delay(60);						
					}						
					// if mode = dmx-4,4dmx-4,24dmx-4 		
					else if( ch_mode ==  CH_4 )// !P08rrrgggbbbD02\0 + !P08WwwwD02\0 
					{
						tx_buf[0] = 0x21 ;  // ! 
						tx_buf[1] = 0x50 ;  // P
						tx_buf[2] = 0x30 ;  // 0	
						tx_buf[3] = 0x38 ;  // 8													
						tx_buf[4] = ((Auto[2].r_pwm/100)+0x030)  ;
						tx_buf[5] = (((Auto[2].r_pwm%100)/10)+0x030)  ; 
						tx_buf[6] = (((Auto[2].r_pwm%100)%10)+0x030) ;				
						tx_buf[7] = ((Auto[2].g_pwm/100)+0x030)  ; 
						tx_buf[8] = (((Auto[2].g_pwm%100)/10)+0x030)  ; 
						tx_buf[9] = (((Auto[2].g_pwm%100)%10)+0x030) ;				
						tx_buf[10] = ((Auto[2].b_pwm/100)+0x030)  ; 
						tx_buf[11] = (((Auto[2].b_pwm%100)/10)+0x030)  ;
						tx_buf[12] = (((Auto[2].b_pwm%100)%10)+0x030) ;	
						tx_buf[13] = 0x44 ;  // D
						tx_buf[14] = 0x30 ;  // 0
						tx_buf[15] = 0x32 ;  // 2						
						tx_buf[16] = 0x00 ;
						HAL_UART_Transmit(&huart4,tx_buf,17,0xffff) ;		
						HAL_Delay(60);
						
						tx_buf[0] = 0x21 ;  // ! 
						tx_buf[1] = 0x50 ;  // P
						tx_buf[2] = 0x30 ;  // 0	
						tx_buf[3] = 0x38 ;  // 8	
						tx_buf[4] = 0x57 ;  // W				
						tx_buf[5] = ((Auto[2].w_pwm/100)+0x030)  ;
						tx_buf[6] = (((Auto[2].w_pwm%100)/10)+0x030)  ; 
						tx_buf[7] = (((Auto[2].w_pwm%100)%10)+0x030) ;				
						tx_buf[8] = 0x44 ;  // D
						tx_buf[9] = 0x30 ;  // 0
						tx_buf[10] = 0x32 ;  // 2						
						tx_buf[11] = 0x00 ;
						HAL_UART_Transmit(&huart4,tx_buf,12,0xffff) ;		
						HAL_Delay(60);											
					}		
				}
				else if( Auto[2].pgm != 8 ) //  --> set app auto timer2 program ( !PxxD02\0 )
				{			
					tx_buf[0] = 0x21 ;  // !
					tx_buf[1] = 0x50 ;  // P					
					tx_buf[2] = (Auto[2].pgm/10 ) + 0x30 ;
					tx_buf[3] = (Auto[2].pgm%10 ) + 0x30 ;				
					tx_buf[4] = 0x44 ;  // D
					tx_buf[5] = 0x30 ;  // 0
					tx_buf[6] = 0x32 ;  // 2
					tx_buf[7] = 0x00 ;
					HAL_UART_Transmit(&huart4,tx_buf,8,0xffff) ;												
					HAL_Delay(60);
				}
					
				// 5.auto brightness timer1   --> set app auto timer1 brightness ( !XxxxD01\0 ) 
				tx_buf[0] = 0x21 ; // !
				tx_buf[1] = 0x58 ; // X					
				tx_buf[2] = ((Auto[1].brightness/100)+0x30)  ;
				tx_buf[3] = (((Auto[1].brightness%100)/10)+0x30)  ; 
				tx_buf[4] = (((Auto[1].brightness%100)%10)+0x30) ;
				tx_buf[5] = 0x44 ;  // D
				tx_buf[6] = 0x30 ;  // 0
				tx_buf[7] = 0x31 ;  // 1
				tx_buf[8] = 0x00 ;
				HAL_UART_Transmit(&huart4,tx_buf,9,0xffff) ;						
				HAL_Delay(60);						
				
				// 6.auto brightness timer2   --> set app auto timer2 brightness ( !XxxxD02\0 ) 
				tx_buf[0] = 0x21 ; // !
				tx_buf[1] = 0x58 ; // X					
				tx_buf[2] = ((Auto[2].brightness/100)+0x30)  ;
				tx_buf[3] = (((Auto[2].brightness%100)/10)+0x30)  ; 
				tx_buf[4] = (((Auto[2].brightness%100)%10)+0x30) ;
				tx_buf[5] = 0x44 ;  // D
				tx_buf[6] = 0x30 ;  // 0
				tx_buf[7] = 0x32 ;  // 2
				tx_buf[8] = 0x00 ;
				HAL_UART_Transmit(&huart4,tx_buf,9,0xffff) ;						
				HAL_Delay(60);						
						
				// 7.auto speed timer1   --> set app auto timer1 speed ( !SxxD01\0 )
				tx_buf[0] = 0x21 ; // !
				tx_buf[1] = 0x53 ; // S
				tx_buf[2] = (((Auto[1].speed)/10)+0x30)  ; 
				tx_buf[3] = (((Auto[1].speed)%10)+0x30) ;
				tx_buf[4] = 0x44 ;  // D
				tx_buf[5] = 0x30 ;  // 0
				tx_buf[6] = 0x31 ;  // 1						
				tx_buf[7] = 0x00 ;
				HAL_UART_Transmit(&huart4,tx_buf,8,0xffff) ;
				HAL_Delay(60);	
						
				// 8.auto speed timer2   --> set app auto timer2 speed ( !SxxD02\0 ) 
				tx_buf[0] = 0x21 ; // !
				tx_buf[1] = 0x53 ; // S
				tx_buf[2] = (((Auto[2].speed)/10)+0x30)  ; 
				tx_buf[3] = (((Auto[2].speed)%10)+0x30) ;
				tx_buf[4] = 0x44 ;  // D
				tx_buf[5] = 0x30 ;  // 0
				tx_buf[6] = 0x32 ;  // 2						
				tx_buf[7] = 0x00 ;
				HAL_UART_Transmit(&huart4,tx_buf,8,0xffff) ;
				HAL_Delay(60);	
						
				// 9.auto timer1  --> set app auto timer1 on/off time (  !D01hh1mm1hh2mm2\0 )	
				temp_cnt = 0x01 ;
				tx_buf[0] = 0x21 ; // !
				tx_buf[1] = 0x44 ; // D	
				tx_buf[2] = 0x30 ; // 0 
				tx_buf[3] = temp_cnt+0x030  ; // 1
				tx_buf[4] = (Auto[temp_cnt].onhour >>4 ) + 0x30 ;  // hh1 
				tx_buf[5] = (Auto[temp_cnt].onhour&0x0f) + 0x30 ;
				tx_buf[6] = (Auto[temp_cnt].onminute>>4 ) + 0x30 ;  // mm1
				tx_buf[7] = (Auto[temp_cnt].onminute&0x0f) + 0x30 ;
				tx_buf[8] = (Auto[temp_cnt].offhour>>4 ) + 0x30 ;  // hh2
				tx_buf[9] = (Auto[temp_cnt].offhour&0x0f) + 0x30 ;
				tx_buf[10] = (Auto[temp_cnt].offminute>>4 ) + 0x30 ;  // mm2
				tx_buf[11] = (Auto[temp_cnt].offminute&0x0f) + 0x30 ;
				tx_buf[12] = 0x00 ;
				HAL_UART_Transmit(&huart4,tx_buf,13,0xffff) ;
				HAL_Delay(60);		
						
				// 10.auto timer2  --> set app auto timer2 on/off time (  !D02hh1mm1hh2mm2\0 )	
				temp_cnt = 0x02 ;
				tx_buf[0] = 0x21 ; // !
				tx_buf[1] = 0x44 ; // D	
				tx_buf[2] = 0x30  ;// 0 
				tx_buf[3] = temp_cnt+ 0x30  ;
				tx_buf[4] = (Auto[temp_cnt].onhour >>4 ) + 0x30 ;  // hh1 
				tx_buf[5] = (Auto[temp_cnt].onhour&0x0f) + 0x30 ;
				tx_buf[6] = (Auto[temp_cnt].onminute>>4 ) + 0x30 ;  // mm1
				tx_buf[7] = (Auto[temp_cnt].onminute&0x0f) + 0x30 ;
				tx_buf[8] = (Auto[temp_cnt].offhour>>4 ) + 0x30 ;  // hh2
				tx_buf[9] = (Auto[temp_cnt].offhour&0x0f) + 0x30 ;
				tx_buf[10] = (Auto[temp_cnt].offminute>>4 ) + 0x30 ;  // mm2
				tx_buf[11] = (Auto[temp_cnt].offminute&0x0f) + 0x30 ;
				tx_buf[12] = 0x00 ;
				HAL_UART_Transmit(&huart4,tx_buf,13,0xffff) ;
				HAL_Delay(60);	
						
				// 11.auto timer2 set date --> set app auto timer2 start/end date(  d02MM1DD1MM2DD2\0 )	
				temp_cnt = 0x02 ;
				tx_buf[0] = 0x21 ; // !
				tx_buf[1] = 0x64 ; // d
				tx_buf[2] = 0x30 ; // 0
				tx_buf[3] = temp_cnt + 0x30  ;
				tx_buf[4] = (Auto[temp_cnt].onmonth >>4 ) + 0x30 ;  // MM1 
				tx_buf[5] = (Auto[temp_cnt].onmonth&0x0f) + 0x30 ;
				tx_buf[6] = (Auto[temp_cnt].ondate>>4 ) + 0x30 ;  // DD1
				tx_buf[7] = (Auto[temp_cnt].ondate&0x0f) + 0x30 ;
				tx_buf[8] = (Auto[temp_cnt].offmonth>>4 ) + 0x30 ;  // MM2
				tx_buf[9] = (Auto[temp_cnt].offmonth&0x0f) + 0x30 ;
				tx_buf[10] = (Auto[temp_cnt].offdate>>4 ) + 0x30 ;  // DD2
				tx_buf[11] = (Auto[temp_cnt].offdate&0x0f) + 0x30 ;
				tx_buf[12] = 0x00 ;
				HAL_UART_Transmit(&huart4,tx_buf,13,0xffff) ;
				HAL_Delay(60);
					// end auto mode initial 		
				//}		
				
				// 五.送出 page 參數值
				// 12. set app page number (  !mpx\0 )	
				tx_buf[0] = 0x21 ;//! 
				tx_buf[1] = 0x6d; //m
				tx_buf[2] = 0x70 ;//p
				tx_buf[3] = (pgm_page_cnt%10) + 0x30 ;  
				HAL_UART_Transmit(&huart4,tx_buf,4,0xffff) ;
				HAL_Delay(60);
				
				
			// 六.送出 初始結束碼參數				
				// intial end!	"!E\0"					
				tx_buf[0] = 0x21 ; 
				tx_buf[1] = 0x45; //E
				tx_buf[2] = 0x00 ; 
				HAL_UART_Transmit(&huart4,tx_buf,3,0xffff) ;
				HAL_Delay(20);					
			}		// !T cmd	
					
//!M cmd  ( app set mode ) 
			else if( cmd[1] == 0x4d ) // "!M0xy\0" cmd 
			{	
				// mode 00 ================================================================================
				if ( ((cmd[2]-0x30)*10 + (cmd[3]-0x30)) == 0x00 ) // manual mode				
				{				
					mode = 0x00 ;			
					
					HAL_TIM_Base_Stop_IT(&htim1);					
					next_program = program ; // load last time manual mode program     
					next_speed = speed ;
					next_brightness = brightness ;
					if( next_program == 0x08 )
					{	
						next_r_pwm	= p08_r_pwm ;
						next_g_pwm	= p08_g_pwm ;
						next_b_pwm	= p08_b_pwm ;
						next_w_pwm	= p08_w_pwm ;
					}					
					load_speed() ; 
					load_brightness();					
					if( (cmd[4]-0x30) == 0x01 )  			
					{	
						output_enable = 0x01 ;   //  manual switch on ( LED on )						
						// Relay ctrl on 
						HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_SET); // PF14 = 1 								
						manual_flag = 1 ;		
						load_pgm();
						M_tx_flag = 1 ; // 立即傳送同步通信訊息旗標 = 1															
						file_int_flag = 1 ; 
					}
					else
					{
						output_enable = 0x00 ;   //  manual switch off ( LED off )	
						// Relay ctrl off 
						HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_RESET); // PF14 = 0 								
						manual_flag = 0 ;														
					}					
				}	
				// mode 01 ===========================================================================		
				else if( (((cmd[2]-0x30)*10 + (cmd[3]-0x30)) == 0x01) && ((cmd[4]-0x30) == 0x01) &&  ((cmd[5]-0x30) == 0x01 ) ) // auto mode timer1 sw on					
				{
					mode = 0x01 ;
					HAL_TIM_Base_Start_IT(&htim1);	 	
					normalday_sw = 1;     //  standard switch on	
					mode1_output() ;
				}
				else if( (((cmd[2]-0x30)*10 + (cmd[3]-0x30)) == 0x01) && ((cmd[4]-0x30) == 0x01) &&  ((cmd[5]-0x30) == 0x00 ) ) // auto mode	timer1 sw off				
				{
					mode = 0x01 ;
					HAL_TIM_Base_Start_IT(&htim1);					
					normalday_sw = 0;     //  standard switch off	
					mode1_output() ;
				}
				else if( (((cmd[2]-0x30)*10 + (cmd[3]-0x30)) == 0x01) && ((cmd[4]-0x30) == 0x02) &&  ((cmd[5]-0x30) == 0x01 ) ) // auto mode	timer2 sw off				
				{
					mode = 0x01 ;
					HAL_TIM_Base_Start_IT(&htim1);					
					holiday_sw = 1;     //  holiday switch on
					mode1_output() ;
				}
				else if( (((cmd[2]-0x30)*10 + (cmd[3]-0x30)) == 0x01) && ((cmd[4]-0x30) == 0x02) &&  ((cmd[5]-0x30) == 0x00 ) ) // auto mode	timer2 sw off				
				{
					mode = 0x01 ;
					HAL_TIM_Base_Start_IT(&htim1);					
					holiday_sw = 0;     //  holiday switch off
					mode1_output() ;
				}							
				// mode = 2 ==========================================================================
				else if( ((cmd[2]-0x30)*10 + (cmd[3]-0x30)) == 0x02 ) // !M02\0 ( auto timer1/timer2 editor mode )	
				{
					mode = 0x02 ;
					// Relay ctrl on 
					HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_SET); // PF14 = 1 
					
					auto_edit_flag = 1 ;	// add cmd !Pxx\0 + !Xxxx\0 + !Sxx\0 show now editor value !					
					HAL_TIM_Base_Stop_IT(&htim1); 
				}													
			}	// end !M				
			
//!P cmd ( set program )				
			else if( cmd[1] == 0x50 ) // "!Pxx\0" or "!PxxD0x\0" or !P08rrrgggbb\0 or !P08rrrgggbbbD0x\0 cmd 
			{	
				//if( ((cmd[2]-0x30)*10 + (cmd[3]-0x30)) < 100 ) // add a !P cmd fliter !P00 ~ 99
				if( ((cmd[2]-0x30)>=0 ) && ((cmd[2]-0x30)<= 9 ) && ((cmd[3]-0x30)>=0 ) && ((cmd[3]-0x30)<= 9 ) ) // add a !P cmd fliter ( 改變過濾方式 )									
				{  
					temp_cnt = (cmd[2]-0x30)*10 + (cmd[3]-0x30) ;				 
					if( (cmd[4]== 0x44) && (cmd[5]== 0x30) )//"D0"	 this is auto "!PxxD0x\0" cmd 一定是mode2
					{
						HAL_TIM_Base_Start_IT(&htim1);					
						if( cmd[6]== 0x31 )      // "D01" 一定是mode2
						{	
								Auto[1].pgm = temp_cnt ;						
						}	
						else if( cmd[6]== 0x32 ) // "D02" 一定是mode2	
						{	
								Auto[2].pgm = temp_cnt ;						
						}	
					}
					else if( (cmd[2]== 0x30) && (cmd[3]== 0x38) )	 // !P08xxxx
					{		
						if( cmd[4]== 0x57 ) // !P08Wwww\0
						{							
							if( (cmd[8]== 0x44) && (cmd[10]== 0x31) ) // !P08WwwwD01\0
							{
								HAL_TIM_Base_Start_IT(&htim1);				
								Auto[1].pgm = 0x08 ;	
								Auto[1].w_pwm = ((cmd[5]-0x30)*100) + ((cmd[6]-0x30)*10) + (cmd[7]-0x30) ;
							}		
							else if( (cmd[8]== 0x44) && (cmd[10]== 0x32) ) // !P08WwwwD02\0
							{
								HAL_TIM_Base_Start_IT(&htim1);	
								Auto[2].pgm = 0x08 ;						
								Auto[2].w_pwm = ((cmd[5]-0x30)*100) + ((cmd[6]-0x30)*10) + (cmd[7]-0x30) ;
							}
							else // this is manual  "!P08Wwww\0" cmd 
							{
								if(  ((cmd[5]-0x30)>=0 ) && ((cmd[5]-0x30)<= 2 ) && ((cmd[6]-0x30)>=0 ) && ((cmd[6]-0x30)<= 9 ) && ((cmd[7]-0x30)>=0 ) && ((cmd[7]-0x30)<= 9 ) )
								{
									next_w_pwm = ((cmd[5]-0x30)*100) + ((cmd[6]-0x30)*10) + (cmd[7]-0x30) ;								
						
								if( (mode == 2) &&	(auto_edit_flag == 0x01) )	
								{	
									next_program = temp_cnt ; // this is for !M01 editor use , no save to brightness !  
								}
								else
								{
									p08_w_pwm = next_w_pwm ;
									program = temp_cnt ;  
									next_program = program ; // this is manual mode program !  				
								}			
								next_speed = speed ;	
								load_speed();	
								load_pgm();							
								output_enable = 0x01 ;   //
								M_tx_flag = 1 ; // 立即傳送同步通信訊息旗標 = 1															
								file_int_flag = 1 ; 
							 }	
							}	// end !P08Wxxx filter						
					  }// end !P08Wxxxx
						else if( (cmd[4] >= 0x30 ) && (cmd[4]<=0x32 ) ) // 0 ~ 2
						{		
							if( (cmd[13]== 0x44) && (cmd[15]== 0x31) ) // !P08rrrgggbbbD01\0
							{
								HAL_TIM_Base_Start_IT(&htim1);				
								Auto[1].pgm = 0x08 ;	
								Auto[1].r_pwm = ((cmd[4]-0x30)*100) + ((cmd[5]-0x30)*10) + (cmd[6]-0x30) ;
								Auto[1].g_pwm = ((cmd[7]-0x30)*100) + ((cmd[8]-0x30)*10) + (cmd[9]-0x30) ;
								Auto[1].b_pwm = ((cmd[10]-0x30)*100) + ((cmd[11]-0x30)*10) + (cmd[12]-0x30) ;						
							}		
							else if( (cmd[13]== 0x44) && (cmd[15]== 0x32) ) // !P08rrrgggbbbD02\0
							{
								HAL_TIM_Base_Start_IT(&htim1);	
								Auto[2].pgm = 0x08 ;						
								Auto[2].r_pwm = ((cmd[4]-0x30)*100) + ((cmd[5]-0x30)*10) + (cmd[6]-0x30) ;
								Auto[2].g_pwm = ((cmd[7]-0x30)*100) + ((cmd[8]-0x30)*10) + (cmd[9]-0x30) ;
								Auto[2].b_pwm = ((cmd[10]-0x30)*100) + ((cmd[11]-0x30)*10) + (cmd[12]-0x30) ;
							}
							//else // this is manual  "!P08rrrgggbbb\0" cmd 
							else if( (cmd[7] >= 0x30 ) && (cmd[7]<=0x32 ) && (cmd[10] >= 0x30 ) && (cmd[10]<=0x32 ) ) // g,b 百位是 0 ~ 2
							{
								if(  ((cmd[4]-0x30)>=0 ) && ((cmd[4]-0x30)<= 2 ) && ((cmd[5]-0x30)>=0 ) && ((cmd[5]-0x30)<= 9 ) && ((cmd[6]-0x30)>=0 ) && ((cmd[6]-0x30)<= 9 )
									&& ((cmd[7]-0x30)>=0 ) && ((cmd[7]-0x30)<= 2 ) && ((cmd[8]-0x30)>=0 ) && ((cmd[9]-0x30)<= 9 ) && ((cmd[9]-0x30)>=0 ) && ((cmd[9]-0x30)<= 9 )
								  && ((cmd[10]-0x30)>=0 ) && ((cmd[10]-0x30)<= 2 ) && ((cmd[11]-0x30)>=0 ) && ((cmd[11]-0x30)<= 9 ) && ((cmd[12]-0x30)>=0 ) && ((cmd[12]-0x30)<= 9 )
								) // "!P08rrrgggbbb\0" cmd filter
								{																
								//HAL_TIM_Base_Stop_IT(&htim6);						
								next_r_pwm = ((cmd[4]-0x30)*100) + ((cmd[5]-0x30)*10) + (cmd[6]-0x30) ;
								next_g_pwm = ((cmd[7]-0x30)*100) + ((cmd[8]-0x30)*10) + (cmd[9]-0x30) ;
								next_b_pwm = ((cmd[10]-0x30)*100) + ((cmd[11]-0x30)*10) + (cmd[12]-0x30) ;	
								//next_w_pwm = 0x00  ;
						
								if( (mode == 2) &&	(auto_edit_flag == 0x01) )	
								{					  
									next_program = temp_cnt ; // this is for !M01 editor use , no save to brightness !  
								}
								else
								{
									program = temp_cnt ;
									p08_r_pwm = next_r_pwm ;
									p08_g_pwm = next_g_pwm ;
									p08_b_pwm = next_b_pwm ;										
									next_program = program ; // this is manual mode program ! 
									speed =  next_speed ;
								}											
								load_speed();
								load_pgm();							
								output_enable = 0x01 ;   //		
								M_tx_flag = 1 ; // 立即傳送同步通信訊息旗標 = 1															
								file_int_flag = 1 ; 
							 }	
							} // "!P08rrrgggbbb\0" cmd filter	end	
						}		
					}	// end !P08xxxx			
					else  // this is manual  "!Pxx\0" cmd 
					{
						next_program = temp_cnt ;						
						if( ch_mode == CH_3 )  	
						{	
							if( next_program == 0x00 )
							{	
								next_r_pwm = 0xff ;  
								next_g_pwm = 0xff ;
								next_b_pwm = 0xff ;	
							}
							else if( next_program == 0x01 ) 	
							{
								next_r_pwm = 0xff ;
								next_g_pwm = 0x00 ;
								next_b_pwm = 0x00 ;																																	
							}		
							else if( next_program == 0x02 ) 	
							{
								next_r_pwm = 0x00 ;
								next_g_pwm = 0xff ;
								next_b_pwm = 0x00 ;																																	
							}		
							else if( next_program == 0x03 ) 	
							{
								next_r_pwm = 0x00 ;
								next_g_pwm = 0x00 ;
								next_b_pwm = 0xff ;																																	
							}		
							else if( next_program == 0x04 ) 	
							{
								next_r_pwm = 0xff ;
								next_g_pwm = 0xff ;
								next_b_pwm = 0x00 ;																																	
							}		
							else if( next_program == 0x05 ) 	
							{
								next_r_pwm = 0x00 ;
								next_g_pwm = 0xff ;
								next_b_pwm = 0xff ;																																	
							}		
							else if( next_program == 0x06 ) 	
							{
								next_r_pwm = 0xff ;
								next_g_pwm = 0x00 ;
								next_b_pwm = 0xff ;																																	
							}		
							else if( next_program == 0x07 ) 	
							{
								next_r_pwm = 0xff ;
								next_g_pwm = 0x7f ;
								next_b_pwm = 0x00 ;																																	
							}																											
						}
						else	if( ch_mode == CH_4 ) // for app 發現一個 bug 修正如下 	
						{	
								if( next_program == 0x00 ) //!P00 --> white red only
								{	
									next_r_pwm = 0xff ;  
									next_g_pwm = 0xff ;
									next_b_pwm = 0xff ;										
								}
								else if( next_program == 0x01 ) //!P01 --> red only 	
								{
									next_r_pwm = 0xff ;
									next_g_pwm = 0x00 ;
									next_b_pwm = 0x00 ;																																	
								}		
								else if( next_program == 0x02 ) //!P02 --> green only		
								{
									next_r_pwm = 0x00 ;
									next_g_pwm = 0xff ;
									next_b_pwm = 0x00 ;																																	
								}		
								else if( next_program == 0x03 ) //!P03 --> blue only	
								{
									next_r_pwm = 0x00 ;
									next_g_pwm = 0x00 ;
									next_b_pwm = 0xff ;																																	
								}		
								else if( next_program == 0x04 ) //!P04 --> yellow only 	
								{
									next_r_pwm = 0xff ;
									next_g_pwm = 0xff ;
									next_b_pwm = 0x00 ;																																	
								}		
								else if( next_program == 0x05 ) //!P05 --> black only	
								{
									next_r_pwm = 0x00 ;
									next_g_pwm = 0x00 ;
									next_b_pwm = 0x00 ;																																	
								}		 
						} 	
						
						if( (mode == 2) &&	(auto_edit_flag == 0x01) )	
						{
							if( ch_mode == CH_4 )
								  if( next_program <= 0x08 )
									{	
										next_program = 0x08 ;   // for app 發現一個 bug 修正
										// is Auto[1].pgm or Auto[2].pgm need to setup ?
									}	
							    else  
										next_program = temp_cnt ;
							else
							  next_program = temp_cnt ;		// this is for !M01 editor use , no save to brightness ! 
						}
						else  // manual mode !Pxx 
						{
							next_program = temp_cnt ;  // add for ct-gateway	 & CT-DX21 & CT-DX24 & CT-DX224 													
							program  = next_program ; 
							if( next_program <= 0x08 ) 
							{	
								p08_r_pwm = next_r_pwm ;
								p08_g_pwm = next_g_pwm ;
								p08_b_pwm = next_b_pwm ;
								p08_w_pwm = next_w_pwm ;								
							}		
							speed = next_speed ;								
						}
						load_speed();
						load_pgm();					
						output_enable = 0x01 ;   //
						M_tx_flag = 1 ; // 立即傳送同步通信訊息旗標 = 1															
						file_int_flag = 1 ; 					
					}									
				} // end !P cmd fliter 	
			} // end !Pxx cmd
					
//!X cmd ( set brightness )					
			else if( cmd[1] == 0x58 ) // "!Xxxx\0" or "!XxxxD0x\0"  cmd 
			{	
				if( (((cmd[2]-0x30)*100 + (cmd[3]-0x30)*10+ (cmd[4]-0x30)) <= 7)&&( ch_mode<= 5 ))  // add a !X cmd fliter				
				{  				
					temp_cnt16 = (cmd[2]-0x30)*100 + (cmd[3]-0x30)*10 + (cmd[4]-0x30) ; 				
					if( cmd[5]== 0x44 )//"D"	 this is auto "!XxxxD0x\0" cmd
					{
						HAL_TIM_Base_Start_IT(&htim1);		
						if( (cmd[6]== 0x30) && (cmd[7]== 0x31) ) // "D01"
						{
							Auto[1].brightness = (uint8_t)temp_cnt16 ;
						}		
						else if( (cmd[6]== 0x30) && (cmd[7]== 0x32) ) // "D02"
						{
							Auto[2].brightness = (uint8_t)temp_cnt16 ;
						}	
					}
					else //this is manual "!Xxxx\0" cmd
					{	
						if( (mode == 2) &&	(auto_edit_flag == 0x01) )
						{	
							//if( next_brightness != temp_cnt16 ) M_tx_flag = 1 ;	  // 立即傳送同步通信訊息旗標 = 1		
							M_tx_flag = 1 ;						
							next_brightness = (uint8_t)temp_cnt16 ; // this is for !M01 editor use , no save to brightness ! 
						}
						else if( mode == 0 ) 
						{
							if( next_brightness != (uint8_t)temp_cnt16 ) M_tx_flag = 1 ;	  // 立即傳送同步通信訊息旗標 = 1														
							brightness = (uint8_t)temp_cnt16 ;  // 8 bit ///hex
							next_brightness = brightness ; 																				
						}
						load_brightness();					
						if( next_program <= 0x08 )load_pgm();
						M_tx_flag = 1 ;	  // 立即傳送同步通信訊息旗標 = 1
					}
				}// end !X cmd fliter	
			} // end !Xxxx\0  cmd
			
//!S cmd ( set speed )				
			else if( cmd[1] == 0x53 ) // "!Sxx" or "!SxxD0x\0" cmd   
			{	
				if(( ((cmd[2]-0x30)*10 + (cmd[3]-0x30)) <= 9)&&( ch_mode<= 5 )) // add a !S cmd fliter 
				{  
					temp_cnt12 = (cmd[2]-0x30)*10 + (cmd[3]-0x30);   				
					if( cmd[4]== 0x44 ) // this is auto "!SxxD0x\0" cmd
					{
						HAL_TIM_Base_Start_IT(&htim1);
						if( (cmd[5]== 0x30) && (cmd[6]== 0x31) ) // "D01"
						{
							Auto[1].speed = temp_cnt12;     
						}		
						else if( (cmd[5]== 0x30) && (cmd[6]== 0x32) ) // "D02"
						{
							Auto[2].speed = temp_cnt12;
						}									
					}
					else	// manual !Sxx\0 cmd 			
					{
						if( (mode == 2) &&	(auto_edit_flag == 0x01) )
						{					  
							//if( next_speed != temp_cnt12 )M_tx_flag = 1 ; // 立即傳送同步通信訊息旗標 = 1															
							M_tx_flag = 1 ;
							next_speed = temp_cnt12 ; // this is for !M01 editor use , no save to speed !
						}
						else if( mode == 0 ) 
						{
							if( next_speed != temp_cnt12 )M_tx_flag = 1 ; // 立即傳送同步通信訊息旗標 = 1																					
							speed = temp_cnt12 ;  
							next_speed = speed ; 
						}	
						load_speed();						
						M_tx_flag = 1 ;	  // 立即傳送同步通信訊息旗標 = 1					
						//HAL_TIM_Base_Start_IT(&htim6);					
					}	
				}	//end !S cmd fliter 
			} // end !Sxx\0 cmd		
			
//!D0 cmd				
			else if( (cmd[1] == 0x44) && (cmd[2] == 0x30) ) // "D0x...." cmd : set timer1/2 timer hh/mm 
			{
				HAL_TIM_Base_Start_IT(&htim1);
				temp_cnt = (cmd[2]-0x30)*10 + (cmd[3]-0x30);  
        if(	temp_cnt <= 2 ) // use Auto[1] & Auto[2] , no use Auto[0] 
				{	
					Auto[temp_cnt].onhour    = (cmd[4]-0x30)*0x10  + (cmd[5]-0x30) ; 
					Auto[temp_cnt].onminute  = (cmd[6]-0x30)*0x10  + (cmd[7]-0x30) ; 
					Auto[temp_cnt].offhour   = (cmd[8]-0x30)*0x10  + (cmd[9]-0x30) ; 
					Auto[temp_cnt].offminute = (cmd[10]-0x30)*0x10  + (cmd[11]-0x30) ; 	
				}	
			}					
//!d02  cmd				
			else if( (cmd[1] == 0x64) && (cmd[2] == 0x30) && (cmd[3] == 0x32)  ) // "d02xxxxx cmd set timer2 date
			{
				HAL_TIM_Base_Start_IT(&htim1);
				Auto[2].onmonth  = (cmd[4]-0x30)*0x10  + (cmd[5]-0x30) ; 
				Auto[2].ondate   = (cmd[6]-0x30)*0x10  + (cmd[7]-0x30) ; 
				Auto[2].offmonth = (cmd[8]-0x30)*0x10  + (cmd[9]-0x30) ; 
				Auto[2].offdate  = (cmd[10]-0x30)*0x10  + (cmd[11]-0x30) ; 
			}																									
//!k  cmd ( close pwr pin(PTC13) when PTB12 == 0 )( shutdown power command or exit ble mode )					
			else if( cmd[1] == 0x6b ) // "!k\0" cmd 
			{	
			  //if( ui_control_mode == 1 )ui_control_mode = 0 ;  // back to pannel ontrol mode
				pgm_cnt = 100  ;  //故意設計一個不同值讓程式可以自動更新
				M_tx_flag = 1 ;	       // 立即傳送同步通信訊息旗標 = 1　												
     		file_int_flag = 1 ;    // 檔案更新旗標設立--- add test		
				
// write eeprom				
				ColdStart_H = 0x00 ;
				ColdStart_L = 0x00 ;
				EE_WriteBuf[126] = ColdStart_H ;
				EE_WriteBuf[127] = ColdStart_L ;				
	  		if(HAL_I2C_Mem_Write(&hi2c2, ADDR_24LC512_Write, 0, I2C_MEMADD_SIZE_16BIT,EE_WriteBuf,EE_BufSize, 0x10) != HAL_OK)Error_Handler();				
				//printf("\r\n EEPROM update .....");
	
				output_enable = 0 ;
				shutdown_flag = 1 ;
				// Relay ctrl off
				HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_RESET); // PF14 = 0 						

				
				/*
			// send uart2 shutdown "!k\0" cmd					
				tx2_buf[0] = 0x21 ;   
				tx2_buf[1] = 0x6b ;  
				tx2_buf[2] = 0x00 ;
				HAL_UART_Transmit(&huart2,tx2_buf,3,0xffff) ;		 // tx uart2 !k\0 cmd ( 3 byte ) 																			
				*/
			}
//!F cmd ( close pwr pin(PTC13) when PTB12 == 0 && I< 30% )( This is for factory down power to 30% command )					
			else if( cmd[1] == 0x46 ) // // "!F\0" cmd  
			{				
				/*
				factory_flag = 1 ;
				tim16_cnt2 = TIM16_1MIN ;
				//HAL_TIM_Base_Start_IT(&htim6);
				//HAL_TIM_Base_Stop_IT(&htim14);
				mode = 0x00 ;
				// send uart2 "!F\0" cmd   
				tx2_buf[0] = 0x21 ;   
				tx2_buf[1] = 0x46 ;  
				tx2_buf[2] = 0x00 ;
				HAL_UART_Transmit(&huart2,tx2_buf,3,0xffff) ;		 // tx uart2 !F\0 cmd ( 3 byte )										
				*/
			}					
//!i cmd identify					
			else if( cmd[1] == 0x69 ) // "!i\0" cmd  identify
			{	
				/*
				// send uart2 "!i\0" cmd   
				tx2_buf[0] = 0x21 ;   
				tx2_buf[1] = 0x69 ;  
				tx2_buf[2] = 0x00 ;
				HAL_UART_Transmit(&huart2,tx2_buf,3,0xffff) ;		 // tx uart2 !i\0 cmd ( 3 byte )
				*/	
				identify = 1 ;
				id_cnt = 7 ;	
				onesec_cnt = 0x00 ;				
			}
//!I  cmd (battery power display					)
			else if ( cmd[1] == 0x49 ) // "!I\0" cmd   battery pwr display for uart2 	
			{	
				/*	
				tx2_buf[0] = 0x21 ;   
				tx2_buf[1] = 0x49 ;  
				tx2_buf[2] = 0x00 ;
				HAL_UART_Transmit(&huart2,tx2_buf,3,0xffff) ;		 // tx uart2 !I\0 cmd ( 3 byte )												
				pwr_flag = 1 ;
				pwr_cnt = 17 ;
				HAL_TIM_Base_Start_IT(&htim6);  // 1ms~100ms output state change 
				sync_bit = 1 ;
				*/
			}
//!p cmd  set passward					
			else if ( cmd[1] == 0x70 ) // "!pxxxx\0" cmd   battery pwr display for uart2 	
			{	
				device_pw[3]= cmd[2] ;
				device_pw[2]= cmd[3] ;
				device_pw[1]= cmd[4] ;
				device_pw[0]= cmd[5] ;
				tx_buf[0] = 0x21 ; // ! 
				tx_buf[1] = 0x70;  //p
				tx_buf[2] = device_pw[3] ;  // save to ram
				tx_buf[3] = device_pw[2] ;	// save to ram 			
				tx_buf[4] = device_pw[1] ;  // save to ram
				tx_buf[5] = device_pw[0] ;  // save to ram
				// next time must be save to eeprom
				
				HAL_UART_Transmit(&huart4,tx_buf,6,0xffff) ; // send to BLE 
				HAL_Delay(60);			

			}
//!G cmd (pixel test cmd )					
			else if ( cmd[1] == 0x47 ) // "!Gxxxxx\0" cmd 	
			{		
				// Relay force on 
				HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_SET); // PF14 = 1 	,relay on
				
				uint16_t j_temp ;
				if( ch_mode <= CH_5 ) // 1 port dmx
				{
#ifdef CT_DX24B					
					live_pixel = (cmd[2]-0x30)*1000 + (cmd[3]-0x30)*100 + (cmd[4]-0x30)*10 +(cmd[5]-0x30) ;
#endif
#ifdef CT_DX224B					
					live_pixel = (cmd[2]-0x30)*10000 + (cmd[3]-0x30)*1000 + (cmd[4]-0x30)*100 +(cmd[5]-0x30)*10 + (cmd[6]-0x30) ;
#endif					
				}	

				debug_flag = 0x01 ;
//---------------- CH1 ------------------------------------------------------------------				
				if( ch_mode == CH_1 ) 
				{		
					for( j = 0 ; j < 12288+4 ; j=j+1 )
					{
#ifdef CT_DX24B						
						if( (live_pixel > 0) && (live_pixel <= 512) ) // ch 1~ 512 
						{	
							if( j == live_pixel  )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}
						else if( 	(live_pixel > 512) && (live_pixel <= 1024 ) ) // ch 512 ~ 1024
						{	
							if( j == (live_pixel-512 + 3072 + 1 ) )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 1024) && (live_pixel <= 1536 ) ) // ch 1025 ~ 1536
						{	
							if( j == (live_pixel-1024) + 3072*2 + 2)										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 1536) && (live_pixel <= 2048 ) )
						{	
							if( j == (live_pixel-1536)+3072*3 + 3 )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
#endif
#ifdef CT_DX224B						
						if( (live_pixel > 0) && (live_pixel <= 3072) ) // p1~p6  1 ~ 3072 
						{	
							if( j == live_pixel  )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}
						else if( 	(live_pixel > 3072) && (live_pixel <= 6144 ) ) // p7~p12 3072 ~ 6144
						{	
							if( j == (live_pixel-3072 + 3072 + 1 ) )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 6144) && (live_pixel <= 9216 ) ) // p13~p18 6145 ~ 9216
						{	
							if( j == (live_pixel-6144) + 3072*2 + 2)										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 9216) && (live_pixel <= 12288 ) ) // p19~p24 9217 ~ 12288
						{	
							if( j == (live_pixel-9216)+3072*3 + 3 )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
#endif					
					}	// end for	
				}
//---------------- CH2 ------------------------------------------------------------------								
				else if( ( ch_mode == CH_2 ) || ( ch_mode == CH_5 ) )
				{	
					for( j = 0 ; j < 12288+4 ; j=j+1 )
					{
#ifdef CT_DX24B												
						if(  (live_pixel > 0) && (live_pixel <= 256) )  // p1 ~ 256
						{	
						if( j ==( 2*live_pixel-1) )										
							dmx_buffer[j] = 0xff ;
						else if( j ==( 2*live_pixel) )						
							dmx_buffer[j] = 0xff ;
						else
								dmx_buffer[j] = 0x00 ;				
						}
						else if( 	(live_pixel > 256) && (live_pixel <= 512 ) ) // p 257 ~ 512
						{	
							if( j ==( 2*(live_pixel-256)-1)+3072 + 1 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 2*(live_pixel-256))+3072 + 1 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 512) && (live_pixel <= 768 ) ) //  p 513 ~ 768
						{	
							if( j ==( 2*(live_pixel-512)-1)+3072*2 + 2 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 2*(live_pixel-512))+3072*2 + 2 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 768) && (live_pixel <= 1024 ) ) // p 769 ~ 1024
						{	
							if( j ==( 2*(live_pixel-768)-1)+3072*3 + 3 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 2*(live_pixel-768))+3072*3 + 3 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
#endif
#ifdef CT_DX224B	
						if(  (live_pixel > 0) && (live_pixel <= 1536) )  // p1 ~ 1536
						{	
							if( j ==( 2*live_pixel-1) )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 2*live_pixel) )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}						
						else if( 	(live_pixel > 1536) && (live_pixel <= 3072 ) ) // p 1537 ~ 3072
						{	
							if( j ==( 2*(live_pixel-1536)-1)+3072 + 1 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 2*(live_pixel-1536)+3072 + 1 )	)					
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 3072) && (live_pixel <= 4608 ) ) // p 3073 ~ 4608
						{	
							if( j ==( 2*(live_pixel-3072)-1)+3072*2 + 2 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 2*(live_pixel-3072))+3072*2 + 2 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 4608) && (live_pixel <= 6144 ) ) // p 4609 ~ 6144
						{	
							if( j ==( 2*(live_pixel-4608)-1)+3072*3 + 3 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 2*(live_pixel-4608))+3072*3 + 3 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
#endif												
					}	// end for										
				} 
//---------------- CH3 ------------------------------------------------------------------				
				else if( ch_mode == CH_3 ) 
				{		
					for( j = 0 ; j < 12288+4 ; j=j+1 )
					{
#ifdef CT_DX24B							
						if(  (live_pixel > 0) && (live_pixel <= 170) )  // p1 ~ 170
						{	
							if( j ==( 3*live_pixel-2) )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-1) )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel) )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}
						else if( 	(live_pixel > 170) && (live_pixel <= 340 ) ) // p 171 ~ 340
						{	
							if( j ==( 3*(live_pixel-170)-2 + 3072 + 1) )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-170)-1)+3072 + 1 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-170))+3072 + 1 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;																							
						}	
						else if( 	(live_pixel > 340) && (live_pixel <= 510 ) )  // p 341 ~ 510
						{	
							if( j ==( 3*(live_pixel-340)-2) +3072*2 + 2 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-340)-1)+3072*2 + 2 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-340))+3072*2 + 2 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 510) && (live_pixel <= 680 ) ) // p 510 ~ 680
						{	
							if( j ==( 3*(live_pixel-510)-2)+3072*3 + 3 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-510)-1)+3072*3 + 3 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-510))+3072*3 + 3 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
#endif
#ifdef CT_DX224B	
						if(  (live_pixel > 0) && (live_pixel <= 170) )  // p1 1 ~ 170
						{	
							if( j ==( 3*live_pixel-2) )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-1) )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-0) )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}		
						else if(  (live_pixel > 170) && (live_pixel <= 340) )  // p2 171 ~ 340
						{	
							if( j ==( 3*live_pixel-2)+2 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-1)+2 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-0)+2 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}		
						else if(  (live_pixel > 340) && (live_pixel <= 510) )  // p3 341 ~ 510
						{	
							if( j ==( 3*live_pixel-2)+4 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-1)+4 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-0)+4 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}		
						else if(  (live_pixel > 510) && (live_pixel <= 680) )  // p4 511 ~ 680
						{	
							if( j ==( 3*live_pixel-2)+6 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-1)+6 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-0)+6 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}		
						else if(  (live_pixel > 680) && (live_pixel <= 850) )  // p5 681 ~ 850
						{	
							if( j ==( 3*live_pixel-2)+8 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-1)+8 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-0)+8 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}		
						else if(  (live_pixel > 850) && (live_pixel <= 1020) )  // p6 851 ~ 1020
						{	
							if( j ==( 3*live_pixel-2)+10 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-1)+10 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-0)+10 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}	
//^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^						
						else if( 	(live_pixel > 1020) && (live_pixel <= 1190 ) ) // p7 1021 ~ 1190
						{	
							if( j ==( 3*(live_pixel-1020)-2) + 3072 + 1 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020)-1)+3072 + 1 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020))+ 3072 + 1 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;			
						}
						else if( 	(live_pixel > 1190) && (live_pixel <= 1360 ) ) // p8 1191 ~ 1360
						{	
							if( j ==( 3*(live_pixel-1020)-2) + 3072 + 1 +2)										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020)-1)+3072 + 1+2 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020))+ 3072 + 1+2 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;			
						}
						else if( 	(live_pixel > 1360) && (live_pixel <= 1530 ) ) // p9 1361 ~ 1530
						{	
							if( j ==( 3*(live_pixel-1020)-2) + 3072 + 1+4 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020)-1)+3072 + 1+4 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020))+ 3072 + 1 +4)						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;			
						}
						else if( 	(live_pixel > 1530) && (live_pixel <= 1700 ) ) // p10 1531 ~ 1700
						{	
							if( j ==( 3*(live_pixel-1020)-2) + 3072 + 1 +6)										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020)-1)+3072 + 1+6 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020))+ 3072 + 1 +6)						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;			
						}
						else if( 	(live_pixel > 1700) && (live_pixel <= 1870 ) ) // p11 1701 ~ 1870 
						{	
							if( j ==( 3*(live_pixel-1020)-2) + 3072 + 1+8 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020)-1)+3072 + 1+8 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020))+ 3072 + 1+8 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;			
						}
						else if( 	(live_pixel > 1870) && (live_pixel <= 2040 ) ) // p12 1871 ~ 2040
						{	
							if( j ==( 3*(live_pixel-1020)-2) + 3072 + 1 +10 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020)-1)+3072 + 1+10 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020))+ 3072 + 1+10 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;			
						}
//^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^						
						else if( 	(live_pixel > 2040) && (live_pixel <= 2210 ) ) // p13 2041 ~ 2210
						{	
							if( j ==( 3*(live_pixel-2040)-2)+ 3072*2 + 2 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040)-1)+ 3072*2 + 2 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040))+ 3072*2 + 2 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}
						else if( 	(live_pixel > 2210) && (live_pixel <= 2380 ) ) // p14 2211 ~ 2380
						{	
							if( j ==( 3*(live_pixel-2040)-2)+ 3072*2 + 2 +2 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040)-1)+ 3072*2 + 2+2 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040))+ 3072*2 + 2+2 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}
						else if( 	(live_pixel > 2380) && (live_pixel <= 2550 ) ) // p15 2381 ~ 2550
						{	
							if( j ==( 3*(live_pixel-2040)-2)+ 3072*2 + 2 +4 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040)-1)+ 3072*2 + 2+4 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040))+ 3072*2 + 2+4 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}
						else if( 	(live_pixel > 2550) && (live_pixel <= 2720 ) ) // p16 2551 ~ 2720
						{	
							if( j ==( 3*(live_pixel-2040)-2)+ 3072*2 + 2 +6 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040)-1)+ 3072*2 + 2+6 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040))+ 3072*2 + 2+6 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}
						else if( 	(live_pixel > 2720) && (live_pixel <= 2890 ) ) // p17 2721 ~ 2890 
						{	
							if( j ==( 3*(live_pixel-2040)-2)+ 3072*2 + 2 +8 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040)-1)+ 3072*2 + 2+8 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040))+ 3072*2 + 2+8 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}
						else if( 	(live_pixel > 2890) && (live_pixel <= 3060 ) ) // p18 2891 ~ 3060
						{	
							if( j ==( 3*(live_pixel-2040)-2)+ 3072*2 + 2 +10 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040)-1)+ 3072*2 + 2+10 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040))+ 3072*2 + 2+10 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}
//^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^						
						else if( 	(live_pixel > 3060) && (live_pixel <= 3230 ) ) // p19 3061 ~ 3230
						{	
							if( j ==( 3*(live_pixel-3060)-2) + 3072*3 + 3 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060)-1)+ 3072*3 + 3 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060))+ 3072*3 + 3 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}
						else if( 	(live_pixel > 3230) && (live_pixel <= 3400 ) ) // p14 3231 ~ 3400
						{	
							if( j ==( 3*(live_pixel-3060)-2) + 3072*3 + 3 +2)										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060)-1)+ 3072*3 + 3+2 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060))+ 3072*3 + 3 +2 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}
						else if( 	(live_pixel > 3400) && (live_pixel <= 3570 ) ) // p15 3401 ~ 3570
						{	
							if( j ==( 3*(live_pixel-3060)-2) + 3072*3 + 3 +4)										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060)-1)+ 3072*3 + 3+4 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060))+ 3072*3 + 3 +4 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}
						else if( 	(live_pixel > 3570) && (live_pixel <= 3740 ) ) // p16 3571 ~ 3740
						{	
							if( j ==( 3*(live_pixel-3060)-2) + 3072*3 + 3 +6)										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060)-1)+ 3072*3 + 3+6 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060))+ 3072*3 + 3 +6 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}
						else if( 	(live_pixel > 3740) && (live_pixel <= 3910 ) ) // p17 3741 ~ 3910 
						{	
							if( j ==( 3*(live_pixel-3060)-2) + 3072*3 + 3 +8)										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060)-1)+ 3072*3 + 3+8 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060))+ 3072*3 + 3 +8 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}
						else if( 	(live_pixel > 3910) && (live_pixel <= 4080 ) ) // p24 3911 ~ 4080
						{	
							if( j ==( 3*(live_pixel-3060)-2) + 3072*3 + 3 +10)										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060)-1)+ 3072*3 + 3+10 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060))+ 3072*3 + 3 +10 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
#endif						
					}	// end for					 					
			  } 					
//---------------- CH4 ------------------------------------------------------------------				
				else if( ch_mode == CH_4 )
				{		
					for( j = 0 ; j < 12288+4 ; j=j+1 )
					{
#ifdef CT_DX24B						
						if(  (live_pixel > 0) && (live_pixel <= 128) )  // p 1 ~ 128
						{	
							if( j ==(4*live_pixel-3) )										
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*live_pixel-2) )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*live_pixel-1) )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*live_pixel) )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}
						else if( 	(live_pixel > 128) && (live_pixel <= 256 ) ) // p 129 ~ 256
						{	
							if( j ==(4*(live_pixel-128)-3)+ 3072 + 1 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-128)-2)+ 3072 + 1 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-128)-1)+ 3072 + 1 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-128)) +3072 + 1 )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 256) && (live_pixel <= 384 ) )  // p 257 ~ 384
						{	
							if( j ==(4*(live_pixel-256)-3)+ 3072*2 + 2 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-256)-2)+ 3072*2 + 2 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-256)-1)+ 3072*2 + 2 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-256))+ 3072*2 + 2 )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 384) && (live_pixel <= 512 ) )  // p 385 ~ 512
						{	
							if( j ==(4*(live_pixel-384)-3)+ 3072*3 + 3 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-384)-2)+ 3072*3 + 3 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-384)-1)+ 3072*3 + 3 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-384))+ 3072*3 + 3 )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}					
#endif						
#ifdef CT_DX224B	
						if(  (live_pixel > 0) && (live_pixel <= 768) )  // p 1 ~ 768
						{	
							if( j ==(4*live_pixel-3) )										
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*live_pixel-2) )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*live_pixel-1) )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*live_pixel) )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}						
						else if( 	(live_pixel > 768) && (live_pixel <= 1536 ) )  // p 769 ~ 1536
						{	
							if( j ==(4*(live_pixel-768)-3)+ 3072 + 1 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-768)-2)+ 3072 + 1 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-768)-1)+ 3072 + 1 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-768)) + 3072 + 1 )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 1536) && (live_pixel <= 2304 ) )  // p 1536 ~ 2304
						{	
							if( j ==(4*(live_pixel-1536)-3)+ 3072*2 + 2 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-1536)-2)+ 3072*2 + 2 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-1536)-1)+ 3072*2 + 2 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-1536))+ 3072*2 + 2 )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 2304) && (live_pixel <= 3072 ) )  // p 2304 ~ 3072
						{	
							if( j ==(4*(live_pixel-2304)-3)+ 3072*3 + 3 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-2304)-2)+ 3072*3 + 3 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-2304)-1)+ 3072*3 + 3 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-2304))+ 3072*3 + 3 )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}					
#endif						
					}		// end for
				 }					
			} 				
//!RxxxGxxxBxxxWxxx\0					 
			else if ( (cmd[1] == 0x52 ) && (cmd[5] == 0x47 ) && (cmd[9] == 0x42 ) && (cmd[13] == 0x57 ) )
			{ 
				
			}				
		}	
// follow maybe no use !					
		else if( ( cmd[1] == 0x52 ) && ( cmd[5] == 0x00 ) ) // "!Rxxx\0"
		{
			
		}			

		
// follow is APP get command	.................................	
// follow is APP get command	.................................
	else if( cmd[0] == 0x3f ) // "?" // get cmd
  {	
//?M cmd 						
			if( cmd[1] == 0x4d )   // ---> app query mode 
			{					
				debug_flag = 0x00 ; // 解除 debug mode 
				
				for ( k = 0 ; k < 12288+4 ; k++ )dmx_buffer[k] = 0x00 ;   // 清空dmx 記憶體所有資料
				
				if( manual_flag == 0 )
				// Relay ctrl off 
				HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_RESET); // PF14 = 0 , relay off										 
				
				tx_buf[0] = 0x21 ; // !
				tx_buf[1] = 0x4d ; // M
				tx_buf[2] = 0x30 ; // 0				
				if( mode == 0x00 ) // manual  ---> !M00x\0
				{	
					tx_buf[3] = 0x30 ; // 0
					if( manual_flag == 1 )
						tx_buf[4] = 0x31 ;			
					else 
						tx_buf[4] = 0x30 ;				
					tx_buf[5] = 0x00 ;
					HAL_UART_Transmit(&huart4,tx_buf,6,0xffff) ;	
					auto_edit_flag = 0 ;	

// mode = 0 action .....					
					next_program = program ; // load last time manual mode program     
					next_speed = speed ;
					next_brightness = brightness ;	
					if( program == 0x08 )
					{
						next_r_pwm	= p08_r_pwm ;
						next_g_pwm	= p08_g_pwm ;
						next_b_pwm	= p08_b_pwm ;
						next_w_pwm	= p08_w_pwm ;	
						now_r_pwm = 127 ;	 // new 2022/03/01						
						now_g_pwm = 127 ;	 // new 2022/03/01						
						now_b_pwm = 127 ;	 // new 2022/03/01						
						now_w_pwm = 127 ;	 // new 2022/03/01												
						if( ch_mode == 0 )
						{	
							now_w_pwm = 127 ;	 // new 2022/03/01
							HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_RESET) ;  //  PTF13 = 0 ,0_10V CTRL = 0 																										
						}	
					}
					
					if( manual_flag == 1 )
					{
						output_enable = 0x01 ;   //  manual switch on ( LED on )												
						HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_SET); // PF14 = 1 ,// Relay ctrl on 								
						manual_flag = 1 ;		
						load_pgm();
						load_speed() ; 
						load_brightness();											
						M_tx_flag = 1 ; // 立即傳送同步通信訊息旗標 = 1															
						file_int_flag = 1 ; 						
					}
					else
					{
						output_enable = 0x00 ;   //  manual switch off ( LED off )	
						// Relay ctrl off 
						HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET); // PB12 = 0 								
						manual_flag = 0 ;														
					}						
					
				}	
				else if( (mode == 0x01) || (mode == 0x02) ) // auto  ---> !M011x\0 + !M012x\0
				{																						// if mode = 2 use ?M\0 back to mode = 1 	
					mode = 1 ;
					HAL_TIM_Base_Start_IT(&htim1); 

					// timer1
					tx_buf[3] = 0x31 ; // 1
					tx_buf[4] = 0x31 ; // 1
					if( normalday_sw == 1 )
					{	
						tx_buf[5] = 0x31 ;
					}	
					else 
					{	
						tx_buf[5] = 0x30 ;
					}	
					tx_buf[6] = 0x00 ;
					HAL_UART_Transmit(&huart4,tx_buf,7,0xffff) ;				
					HAL_Delay(60);
				
					// timer2
					tx_buf[0] = 0x21 ; // !
					tx_buf[1] = 0x4d ; // M
					tx_buf[2] = 0x30 ; // 0
					tx_buf[3] = 0x31 ; // 1
					tx_buf[4] = 0x32 ; // 2
					if( holiday_sw == 1 ) 
					{	
						tx_buf[5] = 0x31 ;
					}
					else 
					{	
						tx_buf[5] = 0x30 ;
					}	
					tx_buf[6] = 0x00 ;
					HAL_UART_Transmit(&huart4,tx_buf,7,0xffff) ;				
					HAL_Delay(60);
					auto_edit_flag = 0 ;
					
// mode = 1 action .....					
					
					holiday_flag = 1 ;
					normalday_flag = 1 ;					
					mode1_output();
				}					
			}							
//			
//?f cmd  00x\0 or ?f01yx\0 ==> !f00x\0 or !f01yx\0
			else  if( cmd[1] == 0x66 ) // ---> app query switch flag(status)
			{
				if( (cmd[2] == 0x30) && (cmd[3] == 0x30) ) // ?f00x\0 cmd  	
				{
					temp_cnt = (cmd[4]-0x30);  					
					tx_buf[0] = 0x21 ;  // !
					tx_buf[1] = 0x66 ; // f				
					tx_buf[2] = 0x30 ; // 0
					tx_buf[3] = 0x30 ; // 0
					if( manual_flag == 1 )
						tx_buf[4] = 0x31 ; // 
					else
						tx_buf[4] = 0x30 ; // 0
					tx_buf[5] = 0x00 ;
					HAL_UART_Transmit(&huart4,tx_buf,6,0xffff) ;				
				}
				else if( (cmd[2] == 0x30) && (cmd[3] == 0x31) ) // ?f01yx\0 cmd
				{
					
					tx_buf[0] = 0x21 ;  // ! 
					tx_buf[1] = 0x66 ;  // f					
					tx_buf[2] = 0x30 ;  // 0
					tx_buf[3] = 0x31 ;	// 1
					if( cmd[4] == 0x31 ) // timer1
					{
						tx_buf[4] = 0x31 ;	// 1
						if( normalday_sw == 1 )	
							tx_buf[5] = 0x31 ;	// 1
						else
							tx_buf[5] = 0x30 ;	// 0
					}	
					else if( cmd[4] == 0x32 ) // timer2
					{
						tx_buf[4] = 0x32 ;	// 2
						if( holiday_sw == 1 )	
							tx_buf[5] = 0x31 ;	// 1
						else
							tx_buf[5] = 0x30 ;	// 0
					}	
					tx_buf[6] = 0x00 ;
					HAL_UART_Transmit(&huart4,tx_buf,7,0xffff) ;
				}		
			}			
			
//?P cmd or ?PD0x\0 				
			else  if( cmd[1] == 0x50 ) // ---> app query program 
			{
				if( (cmd[2] == 0x44) && (cmd[3] == 0x30) ) // ?PD0x\0 cmd  --> !PnnD0x\0	
				{
					temp_cnt = (cmd[4]-0x30);  					
					tx_buf[0] = 0x21 ;  // !
					tx_buf[1] = 0x50 ;  // P					
					tx_buf[2] = (Auto[temp_cnt].pgm/10 ) + 0x30 ;
					tx_buf[3] = (Auto[temp_cnt].pgm%10 ) + 0x30 ;	
					tx_buf[4] = 0x44 ; // D
					tx_buf[5] = 0x30 ; // 0
					tx_buf[6] = 0x30 + temp_cnt ; // "x"
					tx_buf[7] = 0x00 ;
					HAL_UART_Transmit(&huart4,tx_buf,8,0xffff) ;				
				}
				else // ?P\0 cmd --> !Pxx\0
				{
					tx_buf[0] = 0x21 ;  // ! 
					tx_buf[1] = 0x50 ;  // P					
					tx_buf[2] = (program/10 ) + 0x30 ;
					tx_buf[3] = (program%10 ) + 0x30 ;				
					tx_buf[4] = 0x00 ;
					HAL_UART_Transmit(&huart4,tx_buf,5,0xffff) ;
				}		
			}
//?P08 cmd or ?P08D0x  
			else  if( (cmd[1] == 0x50) && (cmd[2] == 0x30) && (cmd[3] == 0x38) )  // ---> app query program 08
			{
				if( (cmd[4] == 0x44) && (cmd[5] == 0x30) ) // ?P08D0x\0 cmd --> !P08rrrgggbbbD0x\0 
				{		
					temp_cnt = cmd[6]-0x30 ;  					
					tx_buf[0] = 0x21 ;  // !
					tx_buf[1] = 0x50 ;  // P
					tx_buf[2] = 0x30 ;  // 0	
					tx_buf[3] = 0x38 ;  // 8							
					tx_buf[4] = ((Auto[temp_cnt].r_pwm/100)+0x030)  ; 
					tx_buf[5] = (((Auto[temp_cnt].r_pwm%100)/10)+0x030) ;
					tx_buf[6] = (((Auto[temp_cnt].r_pwm%100)%10)+0x030) ;
					tx_buf[7] = ((Auto[temp_cnt].g_pwm/100)+0x030)  ; 
					tx_buf[8] = (((Auto[temp_cnt].g_pwm%100)/10)+0x030) ;
					tx_buf[9] = (((Auto[temp_cnt].g_pwm%100)%10)+0x030) ;
					tx_buf[10] = ((Auto[temp_cnt].b_pwm/100)+0x030)  ; 
					tx_buf[11] = (((Auto[temp_cnt].b_pwm%100)/10)+0x030) ;
					tx_buf[12] = (((Auto[temp_cnt].b_pwm%100)%10)+0x030) ;
					tx_buf[13] = 0x44 ; // D
					tx_buf[14] = 0x30 ; // 0
					tx_buf[15] = temp_cnt + 0x30 ;  // 0x031 or ox31 "1" or "0"
					tx_buf[16] = 0x00 ;
					HAL_UART_Transmit(&huart4,tx_buf,17,0xffff) ;
				}
				else // manual // ?P08\0 cmd --> !P08rrrgggbbb\0
				{	
					tx_buf[0] = 0x21 ;   //! 
					tx_buf[1] = 0x50 ;  // P
					tx_buf[2] = 0x30 ;  // 0	
					tx_buf[3] = 0x38 ;  // 8
					tx_buf[4] = ((p08_r_pwm/100)+0x030)  ;
					tx_buf[5] = (((p08_r_pwm%100)/10)+0x030)  ;
					tx_buf[6] = (((p08_r_pwm%100)%10)+0x030) ;				
					tx_buf[7] = ((p08_g_pwm/100)+0x030)  ;
					tx_buf[8] = (((p08_g_pwm%100)/10)+0x030)  ;
					tx_buf[9] = (((p08_g_pwm%100)%10)+0x030) ;				
					tx_buf[10] = ((p08_b_pwm/100)+0x030)  ;
					tx_buf[11] = (((p08_b_pwm%100)/10)+0x030)  ;
					tx_buf[12] = (((p08_b_pwm%100)%10)+0x030) ;				
					tx_buf[13] = 0x00 ;
					HAL_UART_Transmit(&huart4,tx_buf,14,0xffff) ;																				
				}
			}				
//?X cmd or ?XD0x\0  				
			else if( cmd[1] == 0x58  ) // "?X\0" // ---> app query brightness
			{
				if( (cmd[2] == 0x44) && (cmd[3] == 0x30) ) //  ?XD0x\0 cmd --> !XnnnD0x\0 	
				{
					temp_cnt = (cmd[4]-0x30);  					// 8 bit
					tx_buf[0] = 0x21 ;  // tx "!XxxxD0x\0" ( 9 byte )
					tx_buf[1] = 0x58 ; // X
					tx_buf[2] = ((Auto[temp_cnt].brightness/100)+0x30)  ; 
					tx_buf[3] = (((Auto[temp_cnt].brightness%100)/10)+0x30) ;
					tx_buf[4] = (((Auto[temp_cnt].brightness%100)%10)+0x30) ;
					tx_buf[5] = 0x44 ; // D
					tx_buf[6] = 0x30 ; // 0
					tx_buf[7] = temp_cnt + 0x30 ;
					tx_buf[8] = 0x00 ;
					HAL_UART_Transmit(&huart4,tx_buf,9,0xffff) ;					
				}
				else // ?X\0 cmd --> !Xnnn\0
				{
					tx_buf[0] = 0x21 ;  // !
					tx_buf[1] = 0x58 ; // X
					tx_buf[2] = ((brightness/100)+0x30)  ; 
					tx_buf[3] = (((brightness%100)/10)+0x30) ;
					tx_buf[4] = (((brightness%100)%10)+0x30) ;
					tx_buf[5] = 0x00 ;
					HAL_UART_Transmit(&huart4,tx_buf,6,0xffff) ;
				}		
			}	
// ?S\0 or ?SD0x\0  				
			else if( cmd[1] == 0x53  ) // "?S\0" // ---> app query speed
			{	
				if( (cmd[2] == 0x44) && cmd[3] == 0x30 ) //  ?SD0x\0 cmd --> !SnnD0x\0 	
				{
					temp_cnt = (cmd[4]-0x30);  					// 8 bit
					tx_buf[0] = 0x21 ; // !
					tx_buf[1] = 0x53 ; // S
					tx_buf[2] = (((Auto[temp_cnt].speed%100)/10)+0x30) ;
					tx_buf[3] = (((Auto[temp_cnt].speed%100)%10)+0x30) ;
					tx_buf[4] = 0x44 ; // D
					tx_buf[5] = 0x30 ; // 0
					tx_buf[6] = temp_cnt + 0x30 ;
					tx_buf[7] = 0x00 ;
					HAL_UART_Transmit(&huart4,tx_buf,8,0xffff) ;					
				}
				else // ?S\0 cmd --> !Snnn\0
				{
					tx_buf[0] = 0x21 ; // ! 
					tx_buf[1] = 0x53 ; // S
					tx_buf[2] = (((speed%100)/10)+0x30) ;
					tx_buf[3] = (((speed%100)%10)+0x30) ;
					tx_buf[4] = 0x00 ;
					HAL_UART_Transmit(&huart4,tx_buf,5,0xffff) ;														
				}		
			}	
// ?mp\0   				
			else if( (cmd[1] == 0x6d)  && (cmd[2] == 0x70)  ) // "?mp\0" // ---> app query max program page count
			{			
				tx_buf[0] = 0x21 ; // ! 
				tx_buf[1] = 0x6d;  //m
				tx_buf[2] = 0x70 ; //p
				tx_buf[3] = (pgm_page_cnt%10) + 0x30 ;  
				HAL_UART_Transmit(&huart4,tx_buf,4,0xffff) ;
				HAL_Delay(60);
      }	
// ?p\0   				
			else if( cmd[1] == 0x70 )  // "?p\0" // ---> app query passward
			{			
				tx_buf[0] = 0x21 ; // ! 
				tx_buf[1] = 0x70;  //p
				tx_buf[2] = device_pw[3] ; 
				tx_buf[3] = device_pw[2] ;				
				tx_buf[4] = device_pw[1] ;  
				tx_buf[5] = device_pw[0] ;  
				HAL_UART_Transmit(&huart4,tx_buf,6,0xffff) ;
				HAL_Delay(60);
      }	


			
// ?RGBW				
			if( (cmd[1] == 0x52) &&(cmd[2] == 0x47 )&&(cmd[3] == 0x42 )&&(cmd[4] == 0x57 ) ) // "?RGBW\0"
			{
				tx_buf[0] = 0x21 ;   
				tx_buf[1] = 0x52 ;  tx_buf[2] = ((new_r_pwm/100)+0x030)  ; tx_buf[3] = (((new_r_pwm%100)/10)+0x030)  ; tx_buf[4] = (((new_r_pwm%100)%10)+0x030) ;
				tx_buf[5] = 0x47 ;  tx_buf[6] = ((new_g_pwm/100)+0x030)  ; tx_buf[7] = (((new_g_pwm%100)/10)+0x030)  ; tx_buf[8] = (((new_g_pwm%100)%10)+0x030) ;
				tx_buf[9] = 0x42 ;  tx_buf[10] = ((new_b_pwm/100)+0x030) ; tx_buf[11] = (((new_b_pwm%100)/10)+0x030) ; tx_buf[12] = (((new_b_pwm%100)%10)+0x030) ;
				tx_buf[13] = 0x57 ; tx_buf[14] = ((new_w_pwm/100)+0x030) ; tx_buf[15] = (((new_w_pwm%100)/10)+0x030) ; tx_buf[16] = (((new_w_pwm%100)%10)+0x030) ;
				tx_buf[17] = 0x00 ;
				HAL_UART_Transmit(&huart4,tx_buf,18,0xffff) ;		 // tx "!RxxxGxxxBxxxWxxx\0" ( 18 byte ) 			
			}	
// ?R				
			else  if( cmd[1] == 0x52 )  // "?R\0"
			{
				tx_buf[0] = 0x21 ;   
				tx_buf[1] = 0x52 ;  // R
				tx_buf[2] = ((new_r_pwm/100)+0x030)  ; tx_buf[3] = (((new_r_pwm%100)/10)+0x030)  ; tx_buf[4] = (((new_r_pwm%100)%10)+0x030) ;				
				tx_buf[5] = 0x00 ;
				HAL_UART_Transmit(&huart4,tx_buf,6,0xffff) ;		 // tx "!Rxxx\0" ( 6 byte ) 			
			}
// ?G		// green value		
			else if( cmd[1] == 0x47 )  // "?G\0"
			{
				tx_buf[0] = 0x21 ;   
				tx_buf[1] = 0x47 ;  // G
				tx_buf[2] = ((new_g_pwm/100)+0x030)  ; tx_buf[3] = (((new_g_pwm%100)/10)+0x030)  ; tx_buf[4] = (((new_g_pwm%100)%10)+0x030) ;				
				tx_buf[5] = 0x00 ;
				HAL_UART_Transmit(&huart4,tx_buf,6,0xffff) ;		 // tx "!Gxxx\0" ( 6 byte ) 			
			}
// ?B		// blue value		
			else if( cmd[1] == 0x42 ) // "?B\0"
			{
				tx_buf[0] = 0x21 ;   
				tx_buf[1] = 0x42 ; // B 
				tx_buf[2] = ((new_b_pwm/100)+0x030)  ; tx_buf[3] = (((new_b_pwm%100)/10)+0x030)  ; tx_buf[4] = (((new_b_pwm%100)%10)+0x030) ;				
				tx_buf[5] = 0x00 ;
				HAL_UART_Transmit(&huart4,tx_buf,6,0xffff) ;		 // tx "!Bxxx\0" ( 6 byte ) 			
			}
// ?W				
			else if( cmd[1] == 0x57 ) // "?W\0"
			{
				tx_buf[0] = 0x21 ;   
				tx_buf[1] = 0x57 ;  // W
				tx_buf[2] = ((new_w_pwm/100)+0x030)  ; tx_buf[3] = (((new_w_pwm%100)/10)+0x030)  ; tx_buf[4] = (((new_w_pwm%100)%10)+0x030) ;				
				tx_buf[5] = 0x00 ;
				HAL_UART_Transmit(&huart4,tx_buf,6,0xffff) ;		 // tx "!Wxxx\0" ( 6 byte ) 			
			}								

		}
	}

static void Parse_cmd2 (void) // for bluetooth usart command parse
{
  uint16_t j ;
	uint16_t temp_pgm,temp_speed,temp_brightness;

	if( (cmd2[0] == 0x53) && (cmd2[5] == 0x45) )  //  is SxxxxE cmd ?
	{	
		// have a correct cmd !
			ui_control_mode = 2 ;  // chage to UI mode
			mode = 0x00 ; // force to manual mode 
			ch_mode = 15 ;  // ch_mode for UI mode read sd card
			manual_flag = 1 ; 
			normalday_flag = 0 ;
			holiday_flag = 0 ;	
			factory_flag = 0 ;		
			// force relay on				 
			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET); // PB12 = 1 	,// Relay ctrl on					
			ui_cnt = UICMD_CNT ;		
		
// ---- non-debug mode ------------------------------------------------------------------------- 		
		if( ( ((cmd2[1]-0x30)*10 + (cmd2[2]-0x30)) <= 99 ) && ( debug_flag == 0 ) )  // pgm = 00..99
		{
			temp_pgm = (cmd2[1]-0x30)*10 + (cmd2[2]-0x30) ;	
			
			if(	 ( temp_pgm != next_program ) && (temp_pgm != 99) && ( debug_state == 0x00 )  )// 程式有變化 
 			{									
				M_tx_flag = 1 ;	  // 立即傳送同步通信訊息旗標 = 1
				file_int_flag = 1 ; 
				file_cnt = temp_pgm ;
	      next_program = 	(uint8_t)temp_pgm ;
				debug_state = 0x00 ;				
			}
			else if( ( temp_pgm == 99 ) && ( debug_state == 0x00 ) )
			{
				debug_state = 0x01 ;
				// 跳至debug mode all off --> 1sec all on 初始化
				for ( j = 1 ; j < 12288+4 ; j++ )dmx_buffer[j] = 0x00 ;  
			}
			else if( ( temp_pgm != 99 ) && ( debug_state == 0x01 ) )
			{
				debug_flag = 0x01 ;
				debug_state = 0x02 ;
				// here is debug mode init 
			}					
		}	

		if ( ( (cmd2[3]-0x30) <= 9 ) && ( debug_flag == 0 ) && ( debug_state == 0x00 ) ) // speed = 0..9
		{
			temp_speed = cmd2[3]-0x30 ;
			if(	temp_speed != next_speed )// 速度有變化
 			{									
				M_tx_flag = 1 ;	  // 立即傳送同步通信訊息旗標 = 1
		  	next_speed = (uint8_t)temp_speed ;	
			}			
		}

		if ( ( (cmd2[4]-0x30) <= 9 ) && ( debug_flag == 0 ) && ( debug_state == 0x00 ) ) // brightness = 0..7
		{
			temp_brightness = cmd2[4]-0x30 ;
			if(	temp_brightness != next_brightness )// 亮度有變化
 			{									
				M_tx_flag = 1 ;	  // 立即傳送同步通信訊息旗標 = 1
				if( temp_brightness >=7 )							
					next_brightness = 0x07 ;
				else
					next_brightness = (uint8_t)temp_brightness ;				
			}													
		}		
// ---- debug mode ------------------------------------------------------------------------- 		
		if( ( ((cmd2[1]-0x30)*10 + (cmd2[2]-0x30)) <= 99 ) && ( debug_flag == 1 ) )  // 
		{
			temp_pgm = (cmd2[1]-0x30)*10 + (cmd2[2]-0x30) ;	
			if(	 (temp_pgm != 99) && ( debug_state == 0x02 )  )// 程式有變化 
			{				
				live_pixel = (cmd2[1]-0x30)*1000 + (cmd2[2]-0x30)*100 + (cmd2[3]-0x30)*10 + (cmd2[4]-0x30) ;												
//---------------- CH1 ------------------------------------------------------------------				
				if( ch_mode_debug == CH_1 ) 
				{		
					for( j = 1 ; j < 12288+4 ; j=j+1 ) 
					{
#ifdef CT_DX24B						
						if( (live_pixel > 0) && (live_pixel <= 512) ) // ch 1~ 512 
						{	
							if( j == live_pixel  )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}
						else if( 	(live_pixel > 512) && (live_pixel <= 1024 ) ) // ch 512 ~ 1024
						{	
							if( j == (live_pixel-512 + 3072 + 1 ) )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 1024) && (live_pixel <= 1536 ) ) // ch 1025 ~ 1536
						{	
							if( j == (live_pixel-1024) + 3072*2 + 2)										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 1536) && (live_pixel <= 2048 ) )
						{	
							if( j == (live_pixel-1536)+3072*3 + 3 )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}
						else
								dmx_buffer[j] = 0x00 ;    // out of live_pixel range 
#endif
#ifdef CT_DX224B						
						if( (live_pixel > 0) && (live_pixel <= 3072) ) // p1~p6  1 ~ 3072  ,// p13~p18 6145 ~ 9216
						{	
							if( j == live_pixel  )
							{		
								dmx_buffer[j] = 0xff ; 
								dmx_buffer[j+6144] = 0xff ; 
							}	
							else
							{	
								dmx_buffer[j] = 0x00 ;	
								dmx_buffer[j+6144] = 0x00 ; 
							}	
						}
						else if( 	(live_pixel > 3072) && (live_pixel <= 6144 ) ) // p7~p12 3072 ~ 6144 ,// p19~p24 9217 ~ 12288
						{	
							if( j == (live_pixel-3072 + 3072 + 1 ) )
							{		
								dmx_buffer[j] = 0xff ;
								dmx_buffer[j+6144] = 0xff ; 								
							}	
							else
							{	
								dmx_buffer[j] = 0x00 ;	
								dmx_buffer[j+6144] = 0x00 ; 								
							}	
						}
						else
								dmx_buffer[j] = 0x00 ;    // out of live_pixel range						
#endif					
					}	// end for	
				}
//---------------- CH2 ------------------------------------------------------------------								
				else if( ( ch_mode_debug == CH_2 ) )
				{	
					for( j = 1 ; j < 12288+4 ; j=j+1 )
					{
#ifdef CT_DX24B												
						if(  (live_pixel > 0) && (live_pixel <= 256) )  // p1 ~ 256
						{	
						if( j ==( 2*live_pixel-1) )										
							dmx_buffer[j] = 0xff ;
						else if( j ==( 2*live_pixel) )						
							dmx_buffer[j] = 0xff ;
						else
								dmx_buffer[j] = 0x00 ;				
						}
						else if( 	(live_pixel > 256) && (live_pixel <= 512 ) ) // p 257 ~ 512
						{	
							if( j ==( 2*(live_pixel-256)-1)+3072 + 1 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 2*(live_pixel-256))+3072 + 1 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 512) && (live_pixel <= 768 ) ) //  p 513 ~ 768
						{	
							if( j ==( 2*(live_pixel-512)-1)+3072*2 + 2 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 2*(live_pixel-512))+3072*2 + 2 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 768) && (live_pixel <= 1024 ) ) // p 769 ~ 1024
						{	
							if( j ==( 2*(live_pixel-768)-1)+3072*3 + 3 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 2*(live_pixel-768))+3072*3 + 3 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}
						else
								dmx_buffer[j] = 0x00 ;    // out of live_pixel range								
#endif
#ifdef CT_DX224B	
						if(  (live_pixel > 0) && (live_pixel <= 1536) )  // p1 ~ 1536
						{	
							if( j ==( 2*live_pixel-1) )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 2*live_pixel) )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}						
						else if( 	(live_pixel > 1536) && (live_pixel <= 3072 ) ) // p 1537 ~ 3072
						{	
							if( j ==( 2*(live_pixel-1536)-1)+3072 + 1 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 2*(live_pixel-1536)+3072 + 1 )	)					
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 3072) && (live_pixel <= 4608 ) ) // p 3073 ~ 4608
						{	
							if( j ==( 2*(live_pixel-3072)-1)+3072*2 + 2 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 2*(live_pixel-3072))+3072*2 + 2 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 4608) && (live_pixel <= 6144 ) ) // p 4609 ~ 6144
						{	
							if( j ==( 2*(live_pixel-4608)-1)+3072*3 + 3 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 2*(live_pixel-4608))+3072*3 + 3 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else
								dmx_buffer[j] = 0x00 ;    // out of live_pixel range
#endif												
					}	// end for										
				} 
//---------------- CH3 ------------------------------------------------------------------				
				else if( ch_mode_debug == CH_3 ) 
				{		
					for( j = 1 ; j < 12288+4 ; j=j+1 )
					{
#ifdef CT_DX24B							
						if(  (live_pixel > 0) && (live_pixel <= 170) )  // p1 ~ 170
						{	
							if( j ==( 3*live_pixel-2) )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-1) )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel) )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}
						else if( 	(live_pixel > 170) && (live_pixel <= 340 ) ) // p 171 ~ 340
						{	
							if( j ==( 3*(live_pixel-170)-2 + 3072 + 1) )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-170)-1)+3072 + 1 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-170))+3072 + 1 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;																							
						}	
						else if( 	(live_pixel > 340) && (live_pixel <= 510 ) )  // p 341 ~ 510
						{	
							if( j ==( 3*(live_pixel-340)-2) +3072*2 + 2 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-340)-1)+3072*2 + 2 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-340))+3072*2 + 2 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 510) && (live_pixel <= 680 ) ) // p 510 ~ 680
						{	
							if( j ==( 3*(live_pixel-510)-2)+3072*3 + 3 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-510)-1)+3072*3 + 3 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-510))+3072*3 + 3 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else
								dmx_buffer[j] = 0x00 ;    // out of live_pixel range						
#endif
#ifdef CT_DX224B	
						if(  (live_pixel > 0) && (live_pixel <= 170) )  // p1 1 ~ 170
						{	
							if( j ==( 3*live_pixel-2) )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-1) )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-0) )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}		
						else if(  (live_pixel > 170) && (live_pixel <= 340) )  // p2 171 ~ 340
						{	
							if( j ==( 3*live_pixel-2)+2 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-1)+2 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-0)+2 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}		
						else if(  (live_pixel > 340) && (live_pixel <= 510) )  // p3 341 ~ 510
						{	
							if( j ==( 3*live_pixel-2)+4 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-1)+4 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-0)+4 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}		
						else if(  (live_pixel > 510) && (live_pixel <= 680) )  // p4 511 ~ 680
						{	
							if( j ==( 3*live_pixel-2)+6 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-1)+6 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-0)+6 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}		
						else if(  (live_pixel > 680) && (live_pixel <= 850) )  // p5 681 ~ 850
						{	
							if( j ==( 3*live_pixel-2)+8 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-1)+8 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-0)+8 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}		
						else if(  (live_pixel > 850) && (live_pixel <= 1020) )  // p6 851 ~ 1020
						{	
							if( j ==( 3*live_pixel-2)+10 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-1)+10 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*live_pixel-0)+10 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}	
//^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^						
						else if( 	(live_pixel > 1020) && (live_pixel <= 1190 ) ) // p7 1021 ~ 1190
						{	
							if( j ==( 3*(live_pixel-1020)-2) + 3072 + 1 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020)-1)+3072 + 1 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020))+ 3072 + 1 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;			
						}
						else if( 	(live_pixel > 1190) && (live_pixel <= 1360 ) ) // p8 1191 ~ 1360
						{	
							if( j ==( 3*(live_pixel-1020)-2) + 3072 + 1 +2)										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020)-1)+3072 + 1+2 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020))+ 3072 + 1+2 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;			
						}
						else if( 	(live_pixel > 1360) && (live_pixel <= 1530 ) ) // p9 1361 ~ 1530
						{	
							if( j ==( 3*(live_pixel-1020)-2) + 3072 + 1+4 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020)-1)+3072 + 1+4 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020))+ 3072 + 1 +4)						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;			
						}
						else if( 	(live_pixel > 1530) && (live_pixel <= 1700 ) ) // p10 1531 ~ 1700
						{	
							if( j ==( 3*(live_pixel-1020)-2) + 3072 + 1 +6)										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020)-1)+3072 + 1+6 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020))+ 3072 + 1 +6)						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;			
						}
						else if( 	(live_pixel > 1700) && (live_pixel <= 1870 ) ) // p11 1701 ~ 1870 
						{	
							if( j ==( 3*(live_pixel-1020)-2) + 3072 + 1+8 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020)-1)+3072 + 1+8 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020))+ 3072 + 1+8 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;			
						}
						else if( 	(live_pixel > 1870) && (live_pixel <= 2040 ) ) // p12 1871 ~ 2040
						{	
							if( j ==( 3*(live_pixel-1020)-2) + 3072 + 1 +10 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020)-1)+3072 + 1+10 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-1020))+ 3072 + 1+10 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;			
						}
//^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^						
						else if( 	(live_pixel > 2040) && (live_pixel <= 2210 ) ) // p13 2041 ~ 2210
						{	
							if( j ==( 3*(live_pixel-2040)-2)+ 3072*2 + 2 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040)-1)+ 3072*2 + 2 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040))+ 3072*2 + 2 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}
						else if( 	(live_pixel > 2210) && (live_pixel <= 2380 ) ) // p14 2211 ~ 2380
						{	
							if( j ==( 3*(live_pixel-2040)-2)+ 3072*2 + 2 +2 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040)-1)+ 3072*2 + 2+2 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040))+ 3072*2 + 2+2 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}
						else if( 	(live_pixel > 2380) && (live_pixel <= 2550 ) ) // p15 2381 ~ 2550
						{	
							if( j ==( 3*(live_pixel-2040)-2)+ 3072*2 + 2 +4 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040)-1)+ 3072*2 + 2+4 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040))+ 3072*2 + 2+4 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}
						else if( 	(live_pixel > 2550) && (live_pixel <= 2720 ) ) // p16 2551 ~ 2720
						{	
							if( j ==( 3*(live_pixel-2040)-2)+ 3072*2 + 2 +6 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040)-1)+ 3072*2 + 2+6 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040))+ 3072*2 + 2+6 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}
						else if( 	(live_pixel > 2720) && (live_pixel <= 2890 ) ) // p17 2721 ~ 2890 
						{	
							if( j ==( 3*(live_pixel-2040)-2)+ 3072*2 + 2 +8 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040)-1)+ 3072*2 + 2+8 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040))+ 3072*2 + 2+8 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}
						else if( 	(live_pixel > 2890) && (live_pixel <= 3060 ) ) // p18 2891 ~ 3060
						{	
							if( j ==( 3*(live_pixel-2040)-2)+ 3072*2 + 2 +10 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040)-1)+ 3072*2 + 2+10 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-2040))+ 3072*2 + 2+10 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}
//^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^						
						else if( 	(live_pixel > 3060) && (live_pixel <= 3230 ) ) // p19 3061 ~ 3230
						{	
							if( j ==( 3*(live_pixel-3060)-2) + 3072*3 + 3 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060)-1)+ 3072*3 + 3 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060))+ 3072*3 + 3 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}
						else if( 	(live_pixel > 3230) && (live_pixel <= 3400 ) ) // p14 3231 ~ 3400
						{	
							if( j ==( 3*(live_pixel-3060)-2) + 3072*3 + 3 +2)										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060)-1)+ 3072*3 + 3+2 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060))+ 3072*3 + 3 +2 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}
						else if( 	(live_pixel > 3400) && (live_pixel <= 3570 ) ) // p15 3401 ~ 3570
						{	
							if( j ==( 3*(live_pixel-3060)-2) + 3072*3 + 3 +4)										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060)-1)+ 3072*3 + 3+4 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060))+ 3072*3 + 3 +4 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}
						else if( 	(live_pixel > 3570) && (live_pixel <= 3740 ) ) // p16 3571 ~ 3740
						{	
							if( j ==( 3*(live_pixel-3060)-2) + 3072*3 + 3 +6)										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060)-1)+ 3072*3 + 3+6 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060))+ 3072*3 + 3 +6 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}
						else if( 	(live_pixel > 3740) && (live_pixel <= 3910 ) ) // p17 3741 ~ 3910 
						{	
							if( j ==( 3*(live_pixel-3060)-2) + 3072*3 + 3 +8)										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060)-1)+ 3072*3 + 3+8 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060))+ 3072*3 + 3 +8 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}
						else if( 	(live_pixel > 3910) && (live_pixel <= 4080 ) ) // p24 3911 ~ 4080
						{	
							if( j ==( 3*(live_pixel-3060)-2) + 3072*3 + 3 +10)										
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060)-1)+ 3072*3 + 3+10 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==( 3*(live_pixel-3060))+ 3072*3 + 3 +10 )						
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}
						else
								dmx_buffer[j] = 0x00 ;    // out of live_pixel range						
#endif						
					}	// end for					 					
			  } 					
//---------------- CH4 ------------------------------------------------------------------				
				else if( ch_mode_debug == CH_4 )
				{		
					for( j = 1 ; j < 12288+4 ; j=j+1 )
					{
#ifdef CT_DX24B						
						if(  (live_pixel > 0) && (live_pixel <= 128) )  // p 1 ~ 128
						{	
							if( j ==(4*live_pixel-3) )										
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*live_pixel-2) )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*live_pixel-1) )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*live_pixel) )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}
						else if( 	(live_pixel > 128) && (live_pixel <= 256 ) ) // p 129 ~ 256
						{	
							if( j ==(4*(live_pixel-128)-3)+ 3072 + 1 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-128)-2)+ 3072 + 1 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-128)-1)+ 3072 + 1 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-128)) +3072 + 1 )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 256) && (live_pixel <= 384 ) )  // p 257 ~ 384
						{	
							if( j ==(4*(live_pixel-256)-3)+ 3072*2 + 2 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-256)-2)+ 3072*2 + 2 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-256)-1)+ 3072*2 + 2 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-256))+ 3072*2 + 2 )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 384) && (live_pixel <= 512 ) )  // p 385 ~ 512
						{	
							if( j ==(4*(live_pixel-384)-3)+ 3072*3 + 3 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-384)-2)+ 3072*3 + 3 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-384)-1)+ 3072*3 + 3 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-384))+ 3072*3 + 3 )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else
								dmx_buffer[j] = 0x00 ;    // out of live_pixel range
#endif						
#ifdef CT_DX224B	
						if(  (live_pixel > 0) && (live_pixel <= 768) )  // p 1 ~ 768
						{	
							if( j ==(4*live_pixel-3) )										
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*live_pixel-2) )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*live_pixel-1) )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*live_pixel) )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;				
						}						
						else if( 	(live_pixel > 768) && (live_pixel <= 1536 ) )  // p 769 ~ 1536
						{	
							if( j ==(4*(live_pixel-768)-3)+ 3072 + 1 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-768)-2)+ 3072 + 1 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-768)-1)+ 3072 + 1 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-768)) + 3072 + 1 )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 1536) && (live_pixel <= 2304 ) )  // p 1536 ~ 2304
						{	
							if( j ==(4*(live_pixel-1536)-3)+ 3072*2 + 2 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-1536)-2)+ 3072*2 + 2 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-1536)-1)+ 3072*2 + 2 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-1536))+ 3072*2 + 2 )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}	
						else if( 	(live_pixel > 2304) && (live_pixel <= 3072 ) )  // p 2304 ~ 3072
						{	
							if( j ==(4*(live_pixel-2304)-3)+ 3072*3 + 3 )										
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-2304)-2)+ 3072*3 + 3 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-2304)-1)+ 3072*3 + 3 )						
								dmx_buffer[j] = 0xff ;
							else if( j ==(4*(live_pixel-2304))+ 3072*3 + 3 )										
								dmx_buffer[j] = 0xff ;
							else
								dmx_buffer[j] = 0x00 ;								
						}
						else
								dmx_buffer[j] = 0x00 ;    // out of live_pixel range						
#endif						
					}		// end for
				 }				
			}	
			else if( ( temp_pgm == 99 ) && ( debug_state == 0x02 ) )	
			{
				debug_state = 0x03 ;
				// debug mode 反回 UI normal mode  奇偶跳閃初始化
					// CH_1
					if( ch_mode_debug == CH_1 )
					{	
						// P1
						for( j = 1 ; j < 3073 ; j=j+2 )
						{
							dmx_buffer[j] = 0x00 ;   	
							dmx_buffer[j+1] = 0xff ; 						
						}
						//P2
						for( j = 3074 ; j < 6146 ; j=j+2 )
						{
							dmx_buffer[j] = 0x00 ;   	
							dmx_buffer[j+1] = 0xff ; 						
						}
						//P3
						for( j = 6147 ; j < 9219 ; j=j+2 )
						{
							dmx_buffer[j] = 0x00 ;   	
							dmx_buffer[j+1] = 0xff ; 						
						}
						//P4
						for( j = 9220 ; j < 12292 ; j=j+2 )
						{
							dmx_buffer[j] = 0x00 ;   	
							dmx_buffer[j+1] = 0xff ; 						
						}
					}	
					// CH_2
					else if( ch_mode_debug == CH_2 )
					{	
						// P1
						for( j = 1 ; j < 3073 ; j=j+4 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0xff ;   								
							dmx_buffer[j+3] = 0xff ; 						
						}
						//P2
						for( j = 3074 ; j < 6146 ; j=j+4 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0xff ;   								
							dmx_buffer[j+3] = 0xff ; 						
						}
						//P3
						for( j = 6147 ; j < 9219 ; j=j+4 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0xff ;   								
							dmx_buffer[j+3] = 0xff ; 						
						}
						//P4
						for( j = 9220 ; j < 12292 ; j=j+4 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0xff ;   								
							dmx_buffer[j+3] = 0xff ; 						
						}
					}					
					// CH_3
					else if( ch_mode_debug == CH_3 )
					{	
						// p1
						for( j = 1 ; j < 511 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
						//p2
						for( j = 1+512 ; j < 511+512 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
						//p3
						for( j = 1+512*2 ; j < 511+512*2 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
						//p4
						for( j = 1+512*3 ; j < 511+512*3 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
						//p5
						for( j = 1+512*4 ; j < 511+512*4 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
						//p6
						for( j = 1+512*5 ; j < 511+512*5 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}						
						//p7
						for( j = 3074 ; j < 3074+510 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
						//p8
						for( j = 3074+512 ; j < 3074+510+512 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
						//p9
						for( j = 3074+512*2 ; j < 3074+510+512*2 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
						//p10
						for( j = 3074+512*3 ; j < 3074+510+512*3 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
						//p11
						for( j = 3074+512*4 ; j < 3074+510+512*4 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
						//p12
						for( j = 3074+512*5 ; j < 3074+510+512*5 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
						//p13
						for( j = 6147 ; j < 6147+510 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
						//p14
						for( j = 6147+512 ; j < 6147+510+512 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}						
						//p15
						for( j = 6147+512*2 ; j < 6147+510+512*2 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
						//p16
						for( j = 6147+512*3 ; j < 6147+510+512*3 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
						//p17
						for( j = 6147+512*4 ; j < 6147+510+512*4 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
						//p18
						for( j = 6147+512*5 ; j < 6147+510+512*5 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}							
						//p19
						for( j = 9220 ; j < 9220+510 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
						//p20
						for( j = 9220+512 ; j < 9220+510+512 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
						//p21
						for( j = 9220+512*2 ; j < 9220+510+512*2 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
						//p22
						for( j = 9220+512*3 ; j < 9220+510+512*3 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
						//p23
						for( j = 9220+512*4 ; j < 9220+510+512*4 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
						//p24
						for( j = 9220+512*5 ; j < 9220+510+512*5 ; j=j+6 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0xff ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
						}
					}					
					// CH_4
					else if( ch_mode_debug == CH_4 )
					{	
						// P1
						for( j = 1 ; j < 3073 ; j=j+8 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0x00 ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
							dmx_buffer[j+6] = 0xff ;   	
							dmx_buffer[j+7] = 0xff ; 						
						}
						//P2
						for( j = 3074 ; j < 6146 ; j=j+8 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0x00 ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
							dmx_buffer[j+6] = 0xff ;   	
							dmx_buffer[j+7] = 0xff ; 						
						}
						//P3
						for( j = 6147 ; j < 9219 ; j=j+8 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0x00 ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
							dmx_buffer[j+6] = 0xff ;   	
							dmx_buffer[j+7] = 0xff ; 						
						}
						//P4
						for( j = 9220 ; j < 12292 ; j=j+8 )
						{
							dmx_buffer[j] = 0x00 ;  
							dmx_buffer[j+1] = 0x00 ;   	
							dmx_buffer[j+2] = 0x00 ;   								
							dmx_buffer[j+3] = 0x00 ;   								
							dmx_buffer[j+4] = 0xff ;   	
							dmx_buffer[j+5] = 0xff ; 						
							dmx_buffer[j+6] = 0xff ;   	
							dmx_buffer[j+7] = 0xff ; 						
						}
					}						
			}
			else if( ( temp_pgm != 99 ) && ( debug_state == 0x03 ) )
			{
				debug_flag = 0x00 ;
				debug_state = 0x00 ; 
				// return normal UI mode
				M_tx_flag = 1 ;	  // 立即傳送同步通信訊息旗標 = 1
				file_int_flag = 1 ; 
				file_cnt = temp_pgm ;
	      next_program = 	(uint8_t)temp_pgm ;
				
				temp_speed = cmd2[3]-0x30 ;
		  	next_speed = (uint8_t)temp_speed ;	
				
				temp_brightness = cmd2[4]-0x30 ;
				if( temp_brightness >=7 )							
					next_brightness = 0x07 ;
				else
					next_brightness = (uint8_t)temp_brightness ;
			}	
		}				
	}
}


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
	unsigned int j ;
	uint16_t cc ;
	
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_SDIO_SD_Init();
  MX_FATFS_Init();
  MX_TIM12_Init();
  MX_TIM13_Init();
  MX_TIM14_Init();
  MX_UART4_Init();
  MX_UART7_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_RTC_Init();
  MX_TIM1_Init();
  MX_USART3_UART_Init();
  MX_I2C2_Init();
  MX_TIM7_Init();
  MX_DAC_Init();
  MX_IWDG_Init();
  MX_USART6_UART_Init();
  /* USER CODE BEGIN 2 */
	
/*	
//  i2c eeprom test program 	
	//printf("\r\n***************I2C Example*******************************\r\n");

for(i=0; i<128; i++)
    EE_WriteBuf[i]=i;    // WriteBuffer init //

// wrinte date to EEPROM //
if(HAL_I2C_Mem_Write(&hi2c2, ADDR_24LC512_Write, 0, I2C_MEMADD_SIZE_16BIT,EE_WriteBuf,EE_BufSize, 0x10) == HAL_OK)
    //printf("\r\n EEPROM 24C512 page1 Write Test OK \r\n");
else
    //printf("\r\n EEPROM 24C512 page1 Write Test False \r\n");
  
// read date from EEPROM //
HAL_I2C_Mem_Read(&hi2c2, ADDR_24LC512_Read, 0, I2C_MEMADD_SIZE_16BIT,EE_ReadBuf,EE_BufSize, 0x10);
for(i=0; i<128; i++)
    //printf("0x%02X  ",EE_ReadBuf[i]);

if(memcmp(EE_WriteBuf,EE_ReadBuf,EE_BufSize) == 0 ) // check data //
   // printf("\r\n EEPROM 24C512 page1 Read Test OK\r\n");
else
   // printf("\r\n EEPROM 24C512 page1 Read Test False\r\n");


	for(i=0; i<128; i++)EE_WriteBuf[i]=0;    // clear write buffer //
	if(HAL_I2C_Mem_Write(&hi2c2, ADDR_24LC512_Write, 0, I2C_MEMADD_SIZE_16BIT,EE_WriteBuf,EE_BufSize, 0x10) == HAL_OK)
		//printf("\r\n EEPROM 24C512 clear all\r\n");
	HAL_I2C_Mem_Read(&hi2c2, ADDR_24LC512_Read, 0, I2C_MEMADD_SIZE_16BIT,EE_ReadBuf,EE_BufSize, 0x10);

	if( memcpy(EE_WriteBuf,EE_ReadBuf,EE_BufSize) == 0 )
	{ 
		//printf("\r\n EEPROM 24C512 check all ok!\r\n");
    while(1){};
	}		
	while(1){};
*/

//>>>>>>>> Check if the system was resumed from Standby mode >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>	 
  if (__HAL_PWR_GET_FLAG(PWR_FLAG_SB) != RESET) 
  { 
    __HAL_PWR_CLEAR_FLAG(PWR_FLAG_SB); //Clear Standby flag
  }		
	
//>>>>>>>> read mode switch >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>	
// get scan data PB0~PB3 ( limit 0 ~  CH4 )	

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_SET); // PB4 = 1
  delayUS(8);// delay 2.6us		
 
	//---- read ch_mode ------------------------------------------------------------------------------------
re_ch_mode :

// read 3 次
  for( ch_mode_temp1_cnt = 0 ; ch_mode_temp1_cnt <= 2 ; ch_mode_temp1_cnt++ )
	{
		ch_mode_temp1[ch_mode_temp1_cnt] = (uint8_t)( (GPIOB->IDR & 0x000f) ) ; // read from PTB0~3 
		HAL_Delay(500) ;
		HAL_IWDG_Refresh(&hiwdg);		
	}	
	
	if( (ch_mode_temp1[0] == ch_mode_temp1[1]) && (ch_mode_temp1[1] == ch_mode_temp1[2]) ) // 連續3次相同
	{ 
			ch_mode_temp = ch_mode_temp1[0] ;
			if( ch_mode != ch_mode_temp ) // mode switch change
			{		
				ch_mode = ch_mode_temp ;
				BLE_rename();	
			}							
  		ch_mode = ch_mode_temp ;
      ch_mode_debug = ch_mode_temp ;  // use only for UI debug use	
      if( ch_mode_debug == 0x05 ) ch_mode_debug = 0x02 ; // use only for UI debug use			
			goto re_next ;	// no change			
	} 
	goto re_ch_mode ; // 有一次不同就重新抓3次來讀
		
	re_next :
	//------------------------------------------------------------------------------------------
		//>> set output control port >>>>>>>>>>>>>>>>>>>>>>>>>>>>>		
	// check mode is dim-1 ( CH_0 ? ) if yes, set PTA12( 10V_SW on , S+/S- = 0_10v & GND pin )
	if( ch_mode == CH_0 )	// 0_10v mode 
	{	
		HAL_GPIO_WritePin(GPIOF, GPIO_PIN_12,GPIO_PIN_SET) ;  //  PF12 = 1  ( 10V_SW = 1 , S+/S- = 0_10V/ GND )		
		HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_SET);  // PF14 = 1 // Relay ctrl on 
	}	
	else if( ((ch_mode > CH_0) && ( ch_mode <= CH_5 )) ||  ( ch_mode == 15 )  )// dmx mode
	{	
		HAL_GPIO_WritePin(GPIOF, GPIO_PIN_12,GPIO_PIN_RESET) ; //  PF12 = 0  ( 10V_SW = 0 , S+/S- = D+/D- )		
		HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 0x00 ) ;	// force DAC = 0							 
		HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_SET); // PF14 = 1 ,// Relay ctrl on	
		HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_RESET) ;  //  PF13 = 0  ,0_10V CTRL = 0    				 
		
	}
	else // other no use ch_mode
	{	
		HAL_GPIO_WritePin(GPIOF, GPIO_PIN_12,GPIO_PIN_RESET) ; //  PF12 = 0  ( 10V_SW = 0 , S+/S- = D+/D- )		
		HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 0x00 ) ;	// force DAC = 0						
		HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_RESET) ;  //  PF13 = 0  ,0_10V CTRL = 0    				 
		HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_RESET); // PF14 = 0 ,// Relay ctrl off
		HAL_GPIO_WritePin(GPIOF, GPIO_PIN_15, GPIO_PIN_SET); // PF15 = 1 ,dmx led  = 1
		output_enable = 0 ;		
	}	
	
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_RESET); // PB4 = 0
	GPIOD->IDR	= GPIOB->IDR & 0xfff0 ;												
	delayUS(8);	
//>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>

//>>> clear zero buffer >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>	
	for( cc = 1 ; cc<  12288+4 ; cc++ )
	{
		zero[cc] = 0x00 ;
		if( (cc == 00) || ( cc == 3073 ) ||  ( cc == 6146 ) || ( cc == 9219 ) )
		  allon[cc] = 0x00 ;	
		else
			allon[cc] = 0xff ;
	}	
	
	
	for ( j = 0 ; j < 12288+4 ; j++ )dmx_buffer[j] = 0x00 ;   // 清空dmx 記憶體所有資料	
	DMX[0] = 0x00 ;	
	
//>>>>>> uart4 BLE init >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
  for( cc = 0 ; cc<  UART_BUFFER_SIZE ; cc++ )UART_Buffer[cc] = 0x00 ;
	for( cc = 0 ; cc<  64 ; cc++ )UsartType1.RX_pData[cc] = 0x00 ;
	Write = 0 ;  // this is for buffer correct !
	Read = 0 ; 

	__HAL_UART_ENABLE_IT(&huart4, UART_IT_IDLE); 				// UART4 read data register not empty ( new add )
	__HAL_DMA_ENABLE_IT(&hdma_uart4_rx, DMA_IT_TC);  	// enable uart4 DMA Tx cplt interrupt
	__HAL_DMA_DISABLE_IT(&hdma_uart4_rx, DMA_IT_HT); 	// discable half complete interrupt
	HAL_UART_Receive_DMA(&huart4, UsartType1.RX_pData, 64);  // UART4 read data register not empty ( new add )	

//>>>>>> uart6 BLE init(UI)  >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>	
  for( cc = 0 ; cc<  UART6_BUFFER_SIZE ; cc++ )UART6_Buffer[cc] = 0x00 ;
	for( cc = 0 ; cc<  64 ; cc++ )UsartType2.RX2_pData[cc] = 0x00 ;
	Write2 = 0 ;  // this is for buffer correct !
	Read2 = 0 ;
	
	__HAL_UART_ENABLE_IT(&huart6, UART_IT_IDLE); 				// UART6 read data register not empty ( new add )
	__HAL_DMA_ENABLE_IT(&hdma_usart6_rx, DMA_IT_TC);  	// enable uart6 DMA Tx cplt interrupt
	__HAL_DMA_DISABLE_IT(&hdma_usart6_rx, DMA_IT_HT); 	// discable half complete interrupt
	HAL_UART_Receive_DMA(&huart6, UsartType2.RX2_pData, 64);  // UART6 read data register not empty ( new add )	
		
	
//>>>>>> if use BLE　module initial >>>>>>>>>>>>>>>>>>>>>>
  #ifdef E104_BT05_init  // default bps = 115200 		
	// send AT+CONMIN=6 ( 6*1.25ms = 7.5ms min connection time )
	// 41 54 2b 43 4f 4e 4d 49 4e 3d 36
		tx_buf[0] = 0x41 ;tx_buf[1] = 0x54 ;tx_buf[2] = 0x2b ;tx_buf[3] = 0x43 ;tx_buf[4] = 0x4f ;
		tx_buf[5] = 0x4e ;tx_buf[6] = 0x4d ;tx_buf[7] = 0x49 ;tx_buf[8] = 0x4e ;tx_buf[9] = 0x3d ;
		tx_buf[10] = 0x36 ;
		HAL_UART_Transmit(&huart4,tx_buf,11,0xffff) ;					
  	HAL_Delay(500);

	// send AT+CONMAX=8 ( 8*1.25ms = 10ms max connection time )
	// 41 54 2b 43 4f 4e 4d 41 58 3d 38
		tx_buf[0] = 0x41 ;tx_buf[1] = 0x54 ;tx_buf[2] = 0x2b ;tx_buf[3] = 0x43 ;tx_buf[4] = 0x4f ;
		tx_buf[5] = 0x4e ;tx_buf[6] = 0x4d ;tx_buf[7] = 0x41 ;tx_buf[8] = 0x58 ;tx_buf[9] = 0x3d ;
		tx_buf[10] = 0x38 ;
		HAL_UART_Transmit(&huart4,tx_buf,11,0xffff) ;					
  	HAL_Delay(500);

	// send AT+CONTO=100 ( 100*10ms = 1 sec timeout  )
	// 41 54 2b 43 4f 4e 54 4f 3d 31 30 30
		tx_buf[0] = 0x41 ;tx_buf[1] = 0x54 ;tx_buf[2] = 0x2b ;tx_buf[3] = 0x43 ;tx_buf[4] = 0x4f ;
		tx_buf[5] = 0x4e ;tx_buf[6] = 0x54 ;tx_buf[7] = 0x4f ;tx_buf[8] = 0x3d ;tx_buf[9] = 0x31 ;
		tx_buf[10] = 0x30 ;tx_buf[11] = 0x30 ;
		HAL_UART_Transmit(&huart4,tx_buf,12,0xffff) ;					
  	HAL_Delay(500);
	
	// send AT+ADVINTV=160 ( 160*0.625ms = 100ms ADV time )
	// 41 54 2b 41 44 56 49 4e 54 56 3d 31 36 30
		tx_buf[0] = 0x41 ;tx_buf[1] = 0x54 ;tx_buf[2] = 0x2b ;tx_buf[3] = 0x41 ;tx_buf[4] = 0x44 ;
		tx_buf[5] = 0x56 ;tx_buf[6] = 0x49 ;tx_buf[7] = 0x4e ;tx_buf[8] = 0x54 ;tx_buf[9] = 0x56 ;
		tx_buf[10] = 0x3d ;tx_buf[11] = 0x31 ;tx_buf[12] = 0x36 ;tx_buf[13] = 0x30 ;	
		HAL_UART_Transmit(&huart4,tx_buf,14,0xffff) ;					
  	HAL_Delay(500);
		HAL_IWDG_Refresh(&hiwdg);

/*
  // E104-BT05 module use BLE SPP's UUID	

	// send AT+UUIDSVR=E0 FE ( LIKE TLS03 UUID_SERVICE  )
	// 41 54 2b 55 55 49 44 53 56 52 3d E0 FE
		tx_buf[0] = 0x41 ;tx_buf[1] = 0x54 ;tx_buf[2] = 0x2b ;tx_buf[3] = 0x55 ;tx_buf[4] = 0x55 ;
		tx_buf[5] = 0x49 ;tx_buf[6] = 0x44 ;tx_buf[7] = 0x53 ;tx_buf[8] = 0x56 ;tx_buf[9] = 0x52 ;
		tx_buf[10] = 0x3d ;tx_buf[11] = 0xe0 ;tx_buf[12] = 0xfe 	;
		HAL_UART_Transmit(&huart4,tx_buf,13,0xffff) ;					
  	HAL_Delay(500);
	
	// send AT+UUIDCHAR1=E1 FE( LIKE TLS03 UUID_NOTIFY  )
	// 41 54 2b 55 55 49 44 43 48 41 52 31 3d E1 FE
		tx_buf[0] = 0x41 ;tx_buf[1] = 0x54 ;tx_buf[2] = 0x2b ;tx_buf[3] = 0x55 ;tx_buf[4] = 0x55 ;
		tx_buf[5] = 0x49 ;tx_buf[6] = 0x44 ;tx_buf[7] = 0x43 ;tx_buf[8] = 0x48 ;tx_buf[9] = 0x41 ;
		tx_buf[10] = 0x52 ;tx_buf[11] = 0x31 ;tx_buf[12] = 0x3d ;tx_buf[13] = 0xe1 ;tx_buf[14] = 0xfe ;
		HAL_UART_Transmit(&huart4,tx_buf,15,0xffff) ;					
  	HAL_Delay(500);

	// send AT+UUIDCHAR2=E2 FE( LIKE TLS03 UUID_WRITE  )
	// 41 54 2b 55 55 49 44 43 48 41 52 32 3d E2 FE
		tx_buf[0] = 0x41 ;tx_buf[1] = 0x54 ;tx_buf[2] = 0x2b ;tx_buf[3] = 0x55 ;tx_buf[4] = 0x55 ;
		tx_buf[5] = 0x49 ;tx_buf[6] = 0x44 ;tx_buf[7] = 0x43 ;tx_buf[8] = 0x48 ;tx_buf[9] = 0x41 ;
		tx_buf[10] = 0x52 ;tx_buf[11] = 0x32 ;tx_buf[12] = 0x3d ;tx_buf[13] = 0xe2 ;tx_buf[14] = 0xfe ;
		HAL_UART_Transmit(&huart4,tx_buf,15,0xffff) ;					
  	HAL_Delay(500);
*/		
		

	// send AT+UUIDSVR=F0 FF ( UUID_SERVICE  )
	// 41 54 2b 55 55 49 44 53 56 52 3d F0 FF
		tx_buf[0] = 0x41 ;tx_buf[1] = 0x54 ;tx_buf[2] = 0x2b ;tx_buf[3] = 0x55 ;tx_buf[4] = 0x55 ;
		tx_buf[5] = 0x49 ;tx_buf[6] = 0x44 ;tx_buf[7] = 0x53 ;tx_buf[8] = 0x56 ;tx_buf[9] = 0x52 ;
		tx_buf[10] = 0x3d ;tx_buf[11] = 0xf0 ;tx_buf[12] = 0xff 	;
		HAL_UART_Transmit(&huart4,tx_buf,13,0xffff) ;					
  	HAL_Delay(500);
	
	// send AT+UUIDCHAR1=F1 FF( UUID_NOTIFY/read  )
	// 41 54 2b 55 55 49 44 43 48 41 52 31 3d F1 FF
		tx_buf[0] = 0x41 ;tx_buf[1] = 0x54 ;tx_buf[2] = 0x2b ;tx_buf[3] = 0x55 ;tx_buf[4] = 0x55 ;
		tx_buf[5] = 0x49 ;tx_buf[6] = 0x44 ;tx_buf[7] = 0x43 ;tx_buf[8] = 0x48 ;tx_buf[9] = 0x41 ;
		tx_buf[10] = 0x52 ;tx_buf[11] = 0x31 ;tx_buf[12] = 0x3d ;tx_buf[13] = 0xf1 ;tx_buf[14] = 0xff ;
		HAL_UART_Transmit(&huart4,tx_buf,15,0xffff) ;					
  	HAL_Delay(500);

	// send AT+UUIDCHAR2=F2 FF( UUID_WRITE  )
	// 41 54 2b 55 55 49 44 43 48 41 52 32 3d F2 FF
		tx_buf[0] = 0x41 ;tx_buf[1] = 0x54 ;tx_buf[2] = 0x2b ;tx_buf[3] = 0x55 ;tx_buf[4] = 0x55 ;
		tx_buf[5] = 0x49 ;tx_buf[6] = 0x44 ;tx_buf[7] = 0x43 ;tx_buf[8] = 0x48 ;tx_buf[9] = 0x41 ;
		tx_buf[10] = 0x52 ;tx_buf[11] = 0x32 ;tx_buf[12] = 0x3d ;tx_buf[13] = 0xf2 ;tx_buf[14] = 0xff ;
		HAL_UART_Transmit(&huart4,tx_buf,15,0xffff) ;					
  	HAL_Delay(500);	
	
	// send AT+RESET( reset E104_BT05 )
	// 41 54 2b 52 45 53 45 54
		tx_buf[0] = 0x41 ;tx_buf[1] = 0x54 ;tx_buf[2] = 0x2b ;tx_buf[3] = 0x52 ;tx_buf[4] = 0x45 ;
		tx_buf[5] = 0x53 ;tx_buf[6] = 0x45 ;tx_buf[7] = 0x54 ;		
		HAL_UART_Transmit(&huart4,tx_buf,8,0xffff) ;					
  	HAL_Delay(1000);
		HAL_IWDG_Refresh(&hiwdg);

		HAL_GPIO_WritePin(GPIOF, GPIO_PIN_15,GPIO_PIN_SET) ;  //  TEST LED ON!				

	while(1){
			HAL_IWDG_Refresh(&hiwdg);
	};		
#endif

	
		
		
//  >>>>>>>> check EEPROM coldstart >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>			
	HAL_I2C_Mem_Read(&hi2c2, ADDR_24LC512_Read, 0, I2C_MEMADD_SIZE_16BIT,EE_ReadBuf,EE_BufSize, 0x10);
// >> write to EE_WrteBuf
	//printf("\r\nColdStart_H = 0x%02X  ",EE_ReadBuf[126] );
	//printf("\r\nColdStart_L = 0x%02X  ",EE_ReadBuf[127] );		
		
	for(i=0; i<128; i++)EE_WriteBuf[i]=EE_ReadBuf[i];    // WriteBuffer init //		
	if( (EE_ReadBuf[126] == 0x55) && (EE_ReadBuf[127] == 0xaa) )
	{ // eeprom -> ram  有使用過,將eeprom 存至ram 中
		eeprom2ram();		
		if( mode == 0x00 )
    {			
			next_program = program ;
			if( next_program == 0x08 )
			{
				next_r_pwm = p08_r_pwm ;
				next_g_pwm = p08_g_pwm ;
				next_b_pwm = p08_b_pwm ;
				next_w_pwm = p08_w_pwm ;				
			}		
			next_speed = speed ;	
			next_brightness = brightness ;
			load_speed();	
			load_pgm();		
			//printf("\r\nprogram = 0x%02X  ",program );
			//printf("\r\nspeed = 0x%02X  ",speed );
			//printf("\r\nbrightness = 0x%03X  ",brightness );
		
			if( manual_flag == 0 )
			{	
				output_enable = 0x0 ;   //
				
				HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_RESET); // PF14 = 0 // Relay ctrl off  
				//printf("\r\n relay off .....");
			}
			else
			{
				output_enable = 0x1 ;   //
				HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_SET); // PF14 = 1 // Relay ctrl on 
				//printf("\r\n relay on .....");				
			}		
			M_tx_flag = 1 ; // 立即傳送同步通信訊息旗標 = 1															
			file_int_flag = 1 ; 
			HAL_TIM_Base_Stop_IT(&htim1); // 1 sec timer disable ( update chcek rtc time & output enable )			
		}	
		else if( mode == 1 ) // this is app mode ( auto or manual mode )
		{
			HAL_TIM_Base_Start_IT(&htim1); // 1 sec timer enable ( update chcek rtc time & output enable )
		}		
	}	
	else
	{	// ram -> eeprom ,是第一次使用 eeprom 	
		device_pw[0] = default_pw[0] ; 
		device_pw[1] = default_pw[1] ; 
		device_pw[2] = default_pw[2] ; 
		device_pw[3] = default_pw[3] ; 		
		CH_mode_init() ;
		
		ColdStart_H = 0x55 ;
		ColdStart_L = 0xaa ;						
		// write to eeprom
		ram2eeprom();	
		if(HAL_I2C_Mem_Write(&hi2c2, ADDR_24LC512_Write, 0, I2C_MEMADD_SIZE_16BIT,EE_WriteBuf,EE_BufSize, 0x10) != HAL_OK)Error_Handler();
		//printf("\r\n EEPROM first time use .....");
		// SD card initial setting

		HAL_I2C_Mem_Read(&hi2c2, ADDR_24LC512_Read, 0, I2C_MEMADD_SIZE_16BIT,EE_ReadBuf,EE_BufSize, 0x10);
		//printf("\r\nColdStart_H = 0x%02X  ",EE_ReadBuf[126] );
		//printf("\r\nColdStart_L = 0x%02X  ",EE_ReadBuf[127] );		

		HAL_TIM_Base_Stop_IT(&htim1); // 1 sec timer disable ( update chcek rtc time & output enable )			
		if( ch_mode == 0x00 )HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 4095);			
	}		
		
	HAL_TIM_Base_Start_IT(&htim7); // 2sec timer enable for eeprom & time display
	HAL_TIM_Base_Start_IT(&htim14); // 8.33ms timer enable for dmx time base 				

	// >>>>>>>>> 	pannel mode initial setting >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
	//讀取檔案開關( sw1 )----------------------------------------
	//rx_file = 95  ;      // read from digital 4 bit BCD data( 有改變存入新值)
	d_1000 = 0x00 ;
	d_100  = 0x00 ; 	
	digital = (d_1000*10) + d_100 ;  	
	pgm_cnt = digital ;	              // from pannel
  U_file = 0x00 ;	                  // from BLE			
  file_cnt = digital ; 				 
// >>> Pannel mode switch inital read 	>>>>>>>>>>>>>>>>>>>>>>
  //讀取速度開關(sw1 )----------------------------------------	
	//rx_speed = 0x03 ;	
	d_10  = 0x03 ;          // from pannel
	//U_speed = 0x03 ;         
	current_speed = d_10 ; 
		
	//讀取亮度開關(sw2 )----------------------------------------
	d_1 = 0x07 ;            // from pannel  
  d_1_temp = 0x07 ;  
//	U_bright = 0x07 ;       // from BLE	
	bright_data = d_1_temp ;	
	//brightness = 0x07 ;
	
//>>>> sd card initial >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>		
	sd_init();	
	
			

//---開機第一次設定同步通信埠 ------------------------------------------------------------------
  //M_tx_flag = 1 ;	    // 立即傳送同步通信訊息旗標 = 1
	//file_int_flag = 1 ;
	//IntDisable(INT_UART1); // 禁能UART1中斷端口	
//-----------------------------------------------------------------------------------
	next_live_state = 0 ;
	sw_cnt = 0x00 ;	
  one_sec_cnt = 0x00 ;
	flash_cnt = 0x00 ; 	
	
// read ch_mode switch 
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_SET); // PB4 = 1
	delayUS(8);// delay 2.6us 
	
	HAL_DAC_Start(&hdac, DAC_CHANNEL_1);		
			
	shutdown_flag = 0 ;
	HAL_IWDG_Refresh(&hiwdg);

//	HAL_Delay(1000);// maybe no need !
	
	
	
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	
	/* test code 
	for( temp = 0 ; temp<20 ; temp++ )
	{
	i_ptr = 0 ;
	if( f_read(&file0, buffer ,SD_RDBYTE_MAX, &rd)!= FR_OK ){} ;   		
	i_max = rd ;	
	for( 	i_ptr = 0 ; i_ptr<i_max ;i_ptr++ )	
	{	
		//if( (i_ptr%0x10) == 0x00 )printf("\n" );
		//printf("%d ",buffer[i_ptr]);
	}
	
	//printf("rd=%d ",i_max);
	
  }
	*/
	//main while
  while (1)
  {
		uint8_t pp ;
		uint16_t rr ;

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	 if( ui_control_mode == 1 )
	 {	 
		// task1	( check BLE & UI cmd )	 
		Check_cmd() ;
	  Check_cmd2() ;
		 
		// task2	( decode sd card )		 
	  if( (debug_flag == 0x00 ) && ( next_program > 0x08 ) && ( output_enable == 0x01 ) )
	  { 					 
		 sd_decode(); //一次解碼一個畫面( 把sd card 資料轉換成 dxm_buffer[0~12287] )				  			
		 if( ch_mode == 0 )						
		 {		
			 next_w_pwm = dmx_buffer[1] ;
 			 HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_RESET) ;  //  PTF13 = 0 ,0_10V CTRL = 0  																			
			 HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, tabel_10v_1[next_brightness][next_w_pwm] ) ;																										
		  }      				 
	  }	
		
// task3 	( check mode_sw change )		
    if( ble_rename_flag == 1 ) 
    {
	   ble_rename_flag = 0 ;
		 ch_mode = ch_mode_temp ;
		 BLE_rename();
	   CH_mode_init();
		 
// ready copy to eeprom 	 
// 1.copy default rom [00 .. 56] to eeprom rom [00..56]
		 for( pp = 0 ; pp <= 56 ; pp++ )
		 {
			EE_WriteBuf[pp] = default_eeprom[pp];		
		 }
//2. copy [125..127] data to eeprom [125..127]		
		 EE_WriteBuf[125] = ch_mode ;
		 EE_WriteBuf[126] = 0x00 ;
		 EE_WriteBuf[127] = 0x00 ;
		
// 3. write to eeprom		
		 if(HAL_I2C_Mem_Write(&hi2c2, ADDR_24LC512_Write, 0, I2C_MEMADD_SIZE_16BIT,EE_WriteBuf,EE_BufSize, 0x10) != HAL_OK)Error_Handler();
		//printf("\r\n ch_mode change, reset MCU .....");		
		 SCB->AIRCR = 0x05fa0004;    // System RESET!!		
		 pic_state_next = 2 ;
	  }		
		
		
	 }		
	 else if( ui_control_mode == 2 )
	 {	
    // task1	( check UI cmd )		 
		Check_cmd2() ;
		// task2	( decode sd card )		 		 
		if( (debug_flag == 0x00 ) && ( output_enable == 0x01 ) )	   
		  sd_decode(); 		 										
		// task3 ...		  	
		
	 }

// task4 	for  static dimming 
	 
	 if( static_dim_flag == 1 )
	 { 
		 static_dim_flag = 0x00 ;	 
//..........................................................................................		
		if( (ch_mode == 0 ) && ( next_program <= 8 ) && (identify == 0) && (debug_flag == 0) )
		{	
			// dac action 
			if( ( w_pwm_le_flag == 1 ) && ( w_pwm_ge_flag == 0 ) )
			{
				now_w_pwm++ ;
				HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, tabel_10v_1[7][now_w_pwm] ) ;																										
			}
			else if( ( w_pwm_ge_flag == 1 ) && ( w_pwm_le_flag == 0 ) )
			{
				now_w_pwm-- ;
				HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, tabel_10v_1[7][now_w_pwm] ) ;																										
			}
			else
			{ 	
				now_w_pwm = next_w_pwm ;
			}				
			
				for( rr= 0 ;rr<512 ;rr= rr+1 )				
				{
//-----------------------------------------------------------------------------------------					
#ifdef CT_DX24B					
// P1					
//			dmx_buffer[rr+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// P2
					dmx_buffer[3073+rr+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// P3
					dmx_buffer[6146+rr+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// P4					
					dmx_buffer[9219+rr+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
#endif					
//-----------------------------------------------------------------------------------------					
#ifdef CT_DX224B		
// 	p1					
//			dmx_buffer[rr+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// 	p2					
//			dmx_buffer[rr+1+512] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// 	p3					
//			dmx_buffer[rr+1+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// 	p4					
//			dmx_buffer[rr+1+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// 	p5					
//			dmx_buffer[rr+1+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// 	p6					
//			dmx_buffer[rr+1+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p7					
					dmx_buffer[3073+rr+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p8					
					dmx_buffer[3073+rr+1+512] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p9					
					dmx_buffer[3073+rr+1+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p10					
					dmx_buffer[3073+rr+1+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p11					
					dmx_buffer[3073+rr+1+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p12					
					dmx_buffer[3073+rr+1+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm )));					
// p13					
					dmx_buffer[6146+rr+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p14				
					dmx_buffer[6146+rr+1+512] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p15				
					dmx_buffer[6146+rr+1+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p16					
					dmx_buffer[6146+rr+1+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p17					
					dmx_buffer[6146+rr+1+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p18					
					dmx_buffer[6146+rr+1+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p19					
					dmx_buffer[9219+rr+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p20					
					dmx_buffer[9219+rr+1+512] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p21				
					dmx_buffer[9219+rr+1+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p22					
					dmx_buffer[9219+rr+1+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p23					
					dmx_buffer[9219+rr+1+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p24					
					dmx_buffer[9219+rr+1+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm )));					
#endif					
//-----------------------------------------------------------------------------------------
					}			
			
			
			
			// update flag  
				if( ( now_w_pwm < next_w_pwm ) && ( next_w_pwm != 255  )	)
				{	
					w_pwm_le_flag = 1 ; w_pwm_ge_flag = 0 ;
				}
				else if( ( now_w_pwm > next_w_pwm ) && ( next_w_pwm != 0  )	)
				{
					w_pwm_le_flag = 0 ; w_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_w_pwm == 0 )
					{	
						HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11,GPIO_PIN_SET) ;  //  PTB11 = 1 ,0_10V CTRL = 1 
						now_w_pwm = 0 ;
					}
					else if( next_w_pwm == 255 )
					{	
						HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11,GPIO_PIN_RESET) ;  //  PTB11 = 0 ,0_10V CTRL = 0 																			
						now_w_pwm = 255 ;
					}
					else
					{		
						HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11,GPIO_PIN_RESET) ;  //  PTB11 = 0 ,0_10V CTRL = 0 																			
					}					
					w_pwm_ge_flag = 0 ;
					w_pwm_le_flag = 0 ;						
				}			
		}
//..........................................................................................		
		else if( (ch_mode == 1 ) && ( next_program <= 8 ) && (identify == 0) && (debug_flag == 0) )
		{
			// 1ch dmx action 
			if( ( w_pwm_le_flag == 1 ) && ( w_pwm_ge_flag == 0 ) )
			{
				now_w_pwm++ ;
			}
			else if( ( w_pwm_ge_flag == 1 ) && ( w_pwm_le_flag == 0 ) )
			{
				now_w_pwm-- ;
			}
			else
			{ 	
				now_w_pwm = next_w_pwm ;
			}				
		
				
				for( rr= 0 ;rr<512 ;rr= rr+1 )				
				{
//-----------------------------------------------------------------------------------------					
#ifdef CT_DX24B					
// P1					
					dmx_buffer[rr+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// P2
					dmx_buffer[3073+rr+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// P3
					dmx_buffer[6146+rr+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// P4					
					dmx_buffer[9219+rr+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
#endif					
//-----------------------------------------------------------------------------------------					
#ifdef CT_DX224B		
// 	p1					
					dmx_buffer[rr+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// 	p2					
					dmx_buffer[rr+1+512] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// 	p3					
					dmx_buffer[rr+1+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// 	p4					
					dmx_buffer[rr+1+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// 	p5					
					dmx_buffer[rr+1+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// 	p6					
					dmx_buffer[rr+1+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p7					
					dmx_buffer[3073+rr+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p8					
					dmx_buffer[3073+rr+1+512] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p9					
					dmx_buffer[3073+rr+1+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p10					
					dmx_buffer[3073+rr+1+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p11					
					dmx_buffer[3073+rr+1+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p12					
					dmx_buffer[3073+rr+1+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm )));					
// p13					
					dmx_buffer[6146+rr+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p14				
					dmx_buffer[6146+rr+1+512] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p15				
					dmx_buffer[6146+rr+1+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p16					
					dmx_buffer[6146+rr+1+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p17					
					dmx_buffer[6146+rr+1+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p18					
					dmx_buffer[6146+rr+1+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p19					
					dmx_buffer[9219+rr+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p20					
					dmx_buffer[9219+rr+1+512] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p21				
					dmx_buffer[9219+rr+1+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p22					
					dmx_buffer[9219+rr+1+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p23					
					dmx_buffer[9219+rr+1+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p24					
					dmx_buffer[9219+rr+1+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm )));					
#endif					
//-----------------------------------------------------------------------------------------
					}	
			
			// update flag  
				if( ( now_w_pwm < next_w_pwm ) && ( next_w_pwm != 255  )	)
				{	
					w_pwm_le_flag = 1 ; w_pwm_ge_flag = 0 ;
				}
				else if( ( now_w_pwm > next_w_pwm ) && ( next_w_pwm != 0  )	)
				{
					w_pwm_le_flag = 0 ; w_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_w_pwm == 0 )
					{	
						now_w_pwm = 0 ;
					}					
					if( next_w_pwm == 255 )
					{	
						now_w_pwm = 255 ;
					}					
					w_pwm_ge_flag = 0 ;
					w_pwm_le_flag = 0 ;						
				}						
		}
//..........................................................................................		
		else if( ( (ch_mode == CH_2 )|| (ch_mode == CH_5 ) ) && ( next_program <= 8 ) && (identify == 0) && (debug_flag == 0) )
		{
			// r_ch dmx action 
			if( ( r_pwm_le_flag == 1 ) && ( r_pwm_ge_flag == 0 ) )
			{
				now_r_pwm++ ;												
			}
			else if( ( r_pwm_ge_flag == 1 ) && ( r_pwm_le_flag == 0 ) )
			{
				now_r_pwm-- ;									
			}
			else
			{ 	
				now_r_pwm = next_r_pwm ;
			}				
			
			// g_ch dmx action 
			if( ( g_pwm_le_flag == 1 ) && ( g_pwm_ge_flag == 0 ) )
			{
				now_g_pwm++ ;					
			}
			else if( ( g_pwm_ge_flag == 1 ) && ( g_pwm_le_flag == 0 ) )
			{
				now_g_pwm-- ;
			}
			else
			{ 	
				now_g_pwm = next_g_pwm ;
			}	
			
			if( ch_mode == CH_2 )
			{	
					for( rr= 0 ;rr< 256 ;rr= rr+1 )
					{																	
#ifdef CT_DX24B						
// P1					
					dmx_buffer[(2*rr)+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3); // r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[(2*rr)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// P2					
					dmx_buffer[3073+(2*rr)+1]   = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[3073+(2*rr)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// P3					
					dmx_buffer[6146+(2*rr)+1]   = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[6146+(2*rr)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// P4					
					dmx_buffer[9219+(2*rr)+1]   = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[9219+(2*rr)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
#endif	
//-----------------------------------------------------------------------------------------									
#ifdef CT_DX224B				
// 	p1					
					dmx_buffer[2*rr+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[2*rr+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// 	p2					
					dmx_buffer[2*rr+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[2*rr+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// 	p3					
					dmx_buffer[2*rr+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[2*rr+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// 	p4					
					dmx_buffer[2*rr+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[2*rr+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// 	p5					
					dmx_buffer[2*rr+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[2*rr+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// 	p6					
					dmx_buffer[2*rr+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[2*rr+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);														
// p7					
					dmx_buffer[3073+2*rr+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+2*rr+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p8					
					dmx_buffer[3073+2*rr+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+2*rr+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);					
// p9					
					dmx_buffer[3073+2*rr+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+2*rr+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p10					
					dmx_buffer[3073+2*rr+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+2*rr+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p11					
					dmx_buffer[3073+2*rr+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+2*rr+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p12					
					dmx_buffer[3073+2*rr+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+2*rr+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					
// p13					
					dmx_buffer[6146+2*rr+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+2*rr+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p14				
					dmx_buffer[6146+2*rr+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+2*rr+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);					
// p15				
					dmx_buffer[6146+2*rr+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+2*rr+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p16					
					dmx_buffer[6146+2*rr+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+2*rr+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p17					
					dmx_buffer[6146+2*rr+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+2*rr+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p18					
					dmx_buffer[6146+2*rr+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+2*rr+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);					
// p19					
					dmx_buffer[9219+2*rr+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+2*rr+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p20					
					dmx_buffer[9219+2*rr+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+2*rr+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);					
// p21				
					dmx_buffer[9219+2*rr+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+2*rr+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p22					
					dmx_buffer[9219+2*rr+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+2*rr+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p23					
					dmx_buffer[9219+2*rr+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+2*rr+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p24					
					dmx_buffer[9219+2*rr+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+2*rr+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);					
#endif						
					}
					
				}	
				else if( ch_mode == CH_5 )
				{
					for( rr= 0 ;rr<256 ;rr= rr+1 )
					{		
#ifdef CT_DX24B						
// P1					
					dmx_buffer[(2*rr)+1] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11); // r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[(2*rr)+2] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
// P2					
					dmx_buffer[3073+(2*rr)+1]   = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[3073+(2*rr)+2] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
// P3					
					dmx_buffer[6146+(2*rr)+1]   = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[6146+(2*rr)+2] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
// P4					
					dmx_buffer[9219+(2*rr)+1]   = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[9219+(2*rr)+2] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
#endif
//-----------------------------------------------------------------------------------------									
#ifdef CT_DX224B				
// 	p1					
					dmx_buffer[2*rr+1] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[2*rr+2] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
// 	p2					
					dmx_buffer[2*rr+1+512] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[2*rr+2+512] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
// 	p3					
					dmx_buffer[2*rr+1+512*2] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[2*rr+2+512*2] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
// 	p4					
					dmx_buffer[2*rr+1+512*3] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[2*rr+2+512*3] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
// 	p5					
					dmx_buffer[2*rr+1+512*4] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[2*rr+2+512*4] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
// 	p6					
					dmx_buffer[2*rr+1+512*5] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[2*rr+2+512*5] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);													
// p7					
					dmx_buffer[3073+2*rr+1] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[3073+2*rr+2] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
// p8					
					dmx_buffer[3073+2*rr+1+512] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[3073+2*rr+2+512] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);					
// p9					
					dmx_buffer[3073+2*rr+1+512*2] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[3073+2*rr+2+512*2] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
// p10					
					dmx_buffer[3073+2*rr+1+512*3] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[3073+2*rr+2+512*3] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
// p11					
					dmx_buffer[3073+2*rr+1+512*4] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[3073+2*rr+2+512*4] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
// p12					
					dmx_buffer[3073+2*rr+1+512*5] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[3073+2*rr+2+512*5] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
					
// p13					
					dmx_buffer[6146+2*rr+1] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[6146+2*rr+2] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
// p14				
					dmx_buffer[6146+2*rr+1+512] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[6146+2*rr+2+512] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);					
// p15				
					dmx_buffer[6146+2*rr+1+512*2] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[6146+2*rr+2+512*2] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
// p16					
					dmx_buffer[6146+2*rr+1+512*3] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[6146+2*rr+2+512*3] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
// p17					
					dmx_buffer[6146+2*rr+1+512*4] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[6146+2*rr+2+512*4] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
// p18					
					dmx_buffer[6146+2*rr+1+512*5] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[6146+2*rr+2+512*5] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);					
// p19					
					dmx_buffer[9219+2*rr+1] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[9219+2*rr+2] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
// p20					
					dmx_buffer[9219+2*rr+1+512] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[9219+2*rr+2+512] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);					
// p21				
					dmx_buffer[9219+2*rr+1+512*2] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[9219+2*rr+2+512*2] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
// p22					
					dmx_buffer[9219+2*rr+1+512*3] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[9219+2*rr+2+512*3] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
// p23					
					dmx_buffer[9219+2*rr+1+512*4] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[9219+2*rr+2+512*4] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);
// p24					
					dmx_buffer[9219+2*rr+1+512*5] = (unsigned char)( (unsigned long) ((255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1))  >>11);
					dmx_buffer[9219+2*rr+2+512*5] = (unsigned char)( (unsigned long) ( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))      >>11);					
#endif
					}		
				}					
	
//-----------------------------------------------------------------------------------------					
			 	
			
			// r_ch update flag  
				if( ( now_r_pwm < next_r_pwm ) && ( next_r_pwm != 255  )	)
				{	
					r_pwm_le_flag = 1 ; r_pwm_ge_flag = 0 ;
				}
				else if( ( now_r_pwm > next_r_pwm ) && ( next_r_pwm != 0  )	)
				{
					r_pwm_le_flag = 0 ; r_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_r_pwm == 0 )
					{	
						now_r_pwm = 0 ;
					}					
					if( next_r_pwm == 255 )
					{	
						now_r_pwm = 255 ;
					}					
					r_pwm_ge_flag = 0 ;
					r_pwm_le_flag = 0 ;						
				}		

			// g_ch update flag  
				if( ( now_g_pwm < next_g_pwm ) && ( next_g_pwm != 255  )	)
				{	
					g_pwm_le_flag = 1 ; g_pwm_ge_flag = 0 ;
				}
				else if( ( now_g_pwm > next_g_pwm ) && ( next_g_pwm != 0  )	)
				{
					g_pwm_le_flag = 0 ; g_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_g_pwm == 0 )
					{	
						now_g_pwm = 0 ;
					}					
					if( next_g_pwm == 255 )
					{	
						now_g_pwm = 255 ;
					}					
					g_pwm_ge_flag = 0 ;
					g_pwm_le_flag = 0 ;						
				}					
		}	
//..........................................................................................				
		else if( (ch_mode == 3 ) && ( next_program <= 8 ) && (identify == 0) && (debug_flag == 0) )
		{
			// r_ch dmx action 
			if( ( r_pwm_le_flag == 1 ) && ( r_pwm_ge_flag == 0 ) )
			{
				now_r_pwm++ ;
			}
			else if( ( r_pwm_ge_flag == 1 ) && ( r_pwm_le_flag == 0 ) )
			{
				now_r_pwm-- ;
			}
			else
			{ 	
				now_r_pwm = next_r_pwm ;
			}				
			
			// g_ch dmx action 
			if( ( g_pwm_le_flag == 1 ) && ( g_pwm_ge_flag == 0 ) )
			{
				now_g_pwm++ ;
			}
			else if( ( g_pwm_ge_flag == 1 ) && ( g_pwm_le_flag == 0 ) )
			{
				now_g_pwm-- ;
			}
			else
			{ 	
				now_g_pwm = next_g_pwm ;
			}	
			// b_ch dmx action 
			if( ( b_pwm_le_flag == 1 ) && ( b_pwm_ge_flag == 0 ) )
			{
				now_b_pwm++ ;
			}
			else if( ( b_pwm_ge_flag == 1 ) && ( b_pwm_le_flag == 0 ) )
			{
				now_b_pwm-- ;
			}
			else
			{ 	
				now_b_pwm = next_b_pwm ;
			}	
						
			for( rr= 0 ;rr<170 ;rr= rr+1 )													
			{	
//-----------------------------------------------------------------------------------------					
#ifdef CT_DX24B					
// P1					
					dmx_buffer[(3*rr)+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3); // r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[(3*rr)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[(3*rr)+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// P2					
					dmx_buffer[3073+(3*rr)+1]   = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[3073+(3*rr)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+(3*rr)+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// P3					
					dmx_buffer[6146+(3*rr)+1]   = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[6146+(3*rr)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+(3*rr)+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// P4					
					dmx_buffer[9219+(3*rr)+1]   = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[9219+(3*rr)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+(3*rr)+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);										
#endif	
					
//-----------------------------------------------------------------------------------------	
#ifdef CT_DX224B					
// 	p1					
					dmx_buffer[3*rr+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*rr+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*rr+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p2					
					dmx_buffer[3*rr+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*rr+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*rr+3+512] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p3					
					dmx_buffer[3*rr+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*rr+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*rr+3+512*2] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p4					
					dmx_buffer[3*rr+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*rr+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*rr+3+512*3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p5					
					dmx_buffer[3*rr+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*rr+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*rr+3+512*4] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p6					
					dmx_buffer[3*rr+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*rr+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*rr+3+512*5] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
										
// p7					
					dmx_buffer[3073+3*rr+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*rr+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*rr+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p8					
					dmx_buffer[3073+3*rr+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*rr+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*rr+3+512] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p9					
					dmx_buffer[3073+3*rr+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*rr+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*rr+3+512*2] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p10					
					dmx_buffer[3073+3*rr+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*rr+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*rr+3+512*3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p11					
					dmx_buffer[3073+3*rr+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*rr+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*rr+3+512*4] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p12					
					dmx_buffer[3073+3*rr+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*rr+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*rr+3+512*5] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);													
// P13					
					dmx_buffer[6146+3*rr+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*rr+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*rr+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p14					
					dmx_buffer[6146+3*rr+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*rr+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*rr+3+512] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p15					
					dmx_buffer[6146+3*rr+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*rr+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*rr+3+512*2] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p16				
					dmx_buffer[6146+3*rr+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*rr+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*rr+3+512*3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p17					
					dmx_buffer[6146+3*rr+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*rr+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*rr+3+512*4] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p18					
					dmx_buffer[6146+3*rr+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*rr+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*rr+3+512*5] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					
// P19				
					dmx_buffer[9219+3*rr+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*rr+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*rr+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);	

// 	p20					
					dmx_buffer[9219+3*rr+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*rr+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*rr+3+512] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p21					
					dmx_buffer[9219+3*rr+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*rr+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*rr+3+512*2] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p22				
					dmx_buffer[9219+3*rr+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*rr+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*rr+3+512*3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p23					
					dmx_buffer[9219+3*rr+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*rr+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*rr+3+512*4] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p24					
					dmx_buffer[9219+3*rr+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*rr+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*rr+3+512*5] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
#endif
//-----------------------------------------------------------------------------------------
       }			
			// r_ch update flag  
				if( ( now_r_pwm < next_r_pwm ) && ( next_r_pwm != 255  )	)
				{	
					r_pwm_le_flag = 1 ; r_pwm_ge_flag = 0 ;
				}
				else if( ( now_r_pwm > next_r_pwm ) && ( next_r_pwm != 0  )	)
				{
					r_pwm_le_flag = 0 ; r_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_r_pwm == 0 )
					{	
						now_r_pwm = 0 ;
					}					
					if( next_r_pwm == 255 )
					{	
						now_r_pwm = 255 ;
					}					
					r_pwm_ge_flag = 0 ;
					r_pwm_le_flag = 0 ;						
				}		

			// g_ch update flag  
				if( ( now_g_pwm < next_g_pwm ) && ( next_g_pwm != 255  )	)
				{	
					g_pwm_le_flag = 1 ; g_pwm_ge_flag = 0 ;
				}
				else if( ( now_g_pwm > next_g_pwm ) && ( next_g_pwm != 0  )	)
				{
					g_pwm_le_flag = 0 ; g_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_g_pwm == 0 )
					{	
						now_g_pwm = 0 ;
					}					
					if( next_g_pwm == 255 )
					{	
						now_g_pwm = 255 ;
					}					
					g_pwm_ge_flag = 0 ;
					g_pwm_le_flag = 0 ;						
				}					
						
		// b_ch update flag  
				if( ( now_b_pwm < next_b_pwm ) && ( next_b_pwm != 255  )	)
				{	
					b_pwm_le_flag = 1 ; b_pwm_ge_flag = 0 ;
				}
				else if( ( now_b_pwm > next_b_pwm ) && ( next_b_pwm != 0  )	)
				{
					b_pwm_le_flag = 0 ; b_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_b_pwm == 0 )
					{	
						now_b_pwm = 0 ;
					}					
					if( next_b_pwm == 255 )
					{	
						now_b_pwm = 255 ;
					}					
					b_pwm_ge_flag = 0 ;
					b_pwm_le_flag = 0 ;						
				}					
		}	
//..........................................................................................		
		else if( (ch_mode == 4 ) && ( next_program <= 8 ) && (identify == 0) && (debug_flag == 0) )
		{
			// r_ch dmx action 
			if( ( r_pwm_le_flag == 1 ) && ( r_pwm_ge_flag == 0 ) )
			{
				now_r_pwm++ ;
			}
			else if( ( r_pwm_ge_flag == 1 ) && ( r_pwm_le_flag == 0 ) )
			{
				now_r_pwm-- ;
			}
			else
			{ 	
				now_r_pwm = next_r_pwm ;
			}				
			
			// g_ch dmx action 
			if( ( g_pwm_le_flag == 1 ) && ( g_pwm_ge_flag == 0 ) )
			{
				now_g_pwm++ ;
			}
			else if( ( g_pwm_ge_flag == 1 ) && ( g_pwm_le_flag == 0 ) )
			{
				now_g_pwm-- ;
			}
			else
			{ 	
				now_g_pwm = next_g_pwm ;
			}	
			// b_ch dmx action 
			if( ( b_pwm_le_flag == 1 ) && ( b_pwm_ge_flag == 0 ) )
			{
				now_b_pwm++ ;
			}
			else if( ( b_pwm_ge_flag == 1 ) && ( b_pwm_le_flag == 0 ) )
			{
				now_b_pwm-- ;
			}
			else
			{ 	
				now_b_pwm = next_b_pwm ;
			}
			// w_ch dmx action
			if( ( w_pwm_le_flag == 1 ) && ( w_pwm_ge_flag == 0 ) )
			{
				now_w_pwm++ ;
			}
			else if( ( w_pwm_ge_flag == 1 ) && ( w_pwm_le_flag == 0 ) )
			{
				now_w_pwm-- ;
			}
			else
			{ 	
				now_w_pwm = next_w_pwm ;
			}		
				
			for( rr= 0 ;rr<128 ;rr= rr+1 )
			{	
//-----------------------------------------------------------------------------------------	
#ifdef CT_DX24B					
// P1					
					dmx_buffer[(4*rr)+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[(4*rr)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[(4*rr)+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[(4*rr)+4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// P2					
					dmx_buffer[3073+(4*rr)+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+(4*rr)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+(4*rr)+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+(4*rr)+4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// P3					
					dmx_buffer[6146+(4*rr)+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+(4*rr)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+(4*rr)+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+(4*rr)+4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// P4					
					dmx_buffer[9219+(4*rr)+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);				
					dmx_buffer[9219+(4*rr)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);				
					dmx_buffer[9219+(4*rr)+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);				
					dmx_buffer[9219+(4*rr)+4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);	
#endif					
//-----------------------------------------------------------------------------------------
#ifdef CT_DX224B					
// 	p1					
					dmx_buffer[4*rr+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*rr+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*rr+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*rr+4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p2					
					dmx_buffer[4*rr+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*rr+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*rr+3+512] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*rr+4+512] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p3					
					dmx_buffer[4*rr+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*rr+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*rr+3+512*2] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*rr+4+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p4					
					dmx_buffer[4*rr+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*rr+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*rr+3+512*3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*rr+4+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p5					
					dmx_buffer[4*rr+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*rr+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*rr+3+512*4] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*rr+4+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p6					
					dmx_buffer[4*rr+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*rr+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*rr+3+512*5] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*rr+4+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);										
// p7					
					dmx_buffer[3073+4*rr+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*rr+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*rr+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*rr+4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p8					
					dmx_buffer[3073+4*rr+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*rr+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*rr+3+512] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*rr+4+512] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p9					
					dmx_buffer[3073+4*rr+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*rr+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*rr+3+512*2] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*rr+4+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p10					
					dmx_buffer[3073+4*rr+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*rr+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*rr+3+512*3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*rr+4+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p11					
					dmx_buffer[3073+4*rr+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*rr+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*rr+3+512*4] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*rr+4+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p12					
					dmx_buffer[3073+4*rr+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*rr+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*rr+3+512*5] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);													
					dmx_buffer[3073+4*rr+4+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);													
// P13					
					dmx_buffer[6146+4*rr+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*rr+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*rr+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*rr+4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p14					
					dmx_buffer[6146+4*rr+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*rr+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*rr+3+512] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*rr+4+512] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p15					
					dmx_buffer[6146+4*rr+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*rr+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*rr+3+512*2] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*rr+4+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p16				
					dmx_buffer[6146+4*rr+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*rr+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*rr+3+512*3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*rr+4+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p17					
					dmx_buffer[6146+4*rr+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*rr+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*rr+3+512*4] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*rr+4+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p18					
					dmx_buffer[6146+4*rr+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*rr+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*rr+3+512*5] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);					
					dmx_buffer[6146+4*rr+4+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);					
// P19				
					dmx_buffer[9219+4*rr+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*rr+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*rr+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);	
					dmx_buffer[9219+4*rr+4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);	
// 	p20					
					dmx_buffer[9219+4*rr+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*rr+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*rr+3+512] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*rr+4+512] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p21					
					dmx_buffer[9219+4*rr+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*rr+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*rr+3+512*2] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*rr+4+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p22				
					dmx_buffer[9219+4*rr+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*rr+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*rr+3+512*3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*rr+4+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p23					
					dmx_buffer[9219+4*rr+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*rr+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*rr+3+512*4] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*rr+4+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p24					
					dmx_buffer[9219+4*rr+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*rr+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*rr+3+512*5] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*rr+4+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
#endif					
//-----------------------------------------------------------------------------------------
			}		
				
			// r_ch update flag  
				if( ( now_r_pwm < next_r_pwm ) && ( next_r_pwm != 255  )	)
				{	
					r_pwm_le_flag = 1 ; r_pwm_ge_flag = 0 ;
				}
				else if( ( now_r_pwm > next_r_pwm ) && ( next_r_pwm != 0  )	)
				{
					r_pwm_le_flag = 0 ; r_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_r_pwm == 0 )
					{	
						now_r_pwm = 0 ;
					}					
					if( next_r_pwm == 255 )
					{	
						now_r_pwm = 255 ;
					}					
					r_pwm_ge_flag = 0 ;
					r_pwm_le_flag = 0 ;						
				}		

			// g_ch update flag  
				if( ( now_g_pwm < next_g_pwm ) && ( next_g_pwm != 255  )	)
				{	
					g_pwm_le_flag = 1 ; g_pwm_ge_flag = 0 ;
				}
				else if( ( now_g_pwm > next_g_pwm ) && ( next_g_pwm != 0  )	)
				{
					g_pwm_le_flag = 0 ; g_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_g_pwm == 0 )
					{	
						now_g_pwm = 0 ;
					}					
					if( next_g_pwm == 255 )
					{	
						now_g_pwm = 255 ;
					}					
					g_pwm_ge_flag = 0 ;
					g_pwm_le_flag = 0 ;						
				}					
						
		    // b_ch update flag  
				if( ( now_b_pwm < next_b_pwm ) && ( next_b_pwm != 255  )	)
				{	
					b_pwm_le_flag = 1 ; b_pwm_ge_flag = 0 ;
				}
				else if( ( now_b_pwm > next_b_pwm ) && ( next_b_pwm != 0  )	)
				{
					b_pwm_le_flag = 0 ; b_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_b_pwm == 0 )
					{	
						now_b_pwm = 0 ;
					}					
					if( next_b_pwm == 255 )
					{	
						now_b_pwm = 255 ;
					}					
					b_pwm_ge_flag = 0 ;
					b_pwm_le_flag = 0 ;						
				}
				
			// w update flag  
				if( ( now_w_pwm < next_w_pwm ) && ( next_w_pwm != 255  )	)
				{	
					w_pwm_le_flag = 1 ; w_pwm_ge_flag = 0 ;
				}
				else if( ( now_w_pwm > next_w_pwm ) && ( next_w_pwm != 0  )	)
				{
					w_pwm_le_flag = 0 ; w_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_w_pwm == 0 )
					{	
						now_w_pwm = 0 ;
					}					
					if( next_w_pwm == 255 )
					{	
						now_w_pwm = 255 ;
					}					
					w_pwm_ge_flag = 0 ;
					w_pwm_le_flag = 0 ;						
				}		
				
		}
//......end ....................................................................................		
		 
		 
		 
	 
	 }
	 
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Configure the main internal regulator output voltage 
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  /** Initializes the CPU, AHB and APB busses clocks 
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE
                              |RCC_OSCILLATORTYPE_LSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSEState = RCC_LSE_BYPASS;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 3;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 8;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Activate the Over-Drive mode 
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB busses clocks 
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_RTC;
  PeriphClkInitStruct.RTCClockSelection = RCC_RTCCLKSOURCE_LSE;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
static void load_pgm(void)  // 設定下一個要輸出的program 種類( manual , timer1 or timer2 )
{	
//	uint16_t temp ;
	unsigned int bb ;
	
	if( ui_control_mode == 0 )//pannel mode
	{
	  next_program = digital ;
  }

	if( output_enable == 1 )
	{					
		if( next_program < 8 )   // // direct run sd card program !
		{
			if( ch_mode == CH_3 )
			{			  				
				if( next_program == 0x00 )
				{			
					next_r_pwm = 0xff ;
					next_g_pwm = 0xff ;
					next_b_pwm = 0xff ;						
				}				
				else if ( next_program == 0x01 ) 
				{			
					next_r_pwm = 0xff ;
					next_g_pwm = 0x00 ;
					next_b_pwm = 0x00 ;						
				}
				else if ( next_program == 0x02 ) 
				{			
					next_r_pwm = 0x00 ;
					next_g_pwm = 0xff ;
					next_b_pwm = 0x00 ;						
				}
				else if ( next_program == 0x03 ) 
				{			
					next_r_pwm = 0x00 ;
					next_g_pwm = 0x00 ;
					next_b_pwm = 0xff ;						
				}
				else if ( next_program == 0x04 ) 
				{			
					next_r_pwm = 0xff ;
					next_g_pwm = 0xff ;
					next_b_pwm = 0x00 ;						
				}
				else if ( next_program == 0x05 ) 
				{			
					next_r_pwm = 0x00 ;
					next_g_pwm = 0xff ;
					next_b_pwm = 0xff ;						
				}																
				else if ( next_program == 0x06 ) 
				{			
					next_r_pwm = 0xff ;
					next_g_pwm = 0x00 ;
					next_b_pwm = 0xff ;						
				}																
				else if ( next_program == 0x07 ) 
				{			
					next_r_pwm = 0xff ;
					next_g_pwm = 0x7f ;
					next_b_pwm = 0x00 ;						
				}																

								
				for( bb= 0 ;bb<170 ;bb= bb+1 )										
				{		
//------------------------------------------------------------------------------
#ifdef CT_DX24B					
// P1					
					dmx_buffer[(3*bb)+1] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3); // r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[(3*bb)+2] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[(3*bb)+3] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// P2					
					dmx_buffer[3073+(3*bb)+1] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[3073+(3*bb)+2] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+(3*bb)+3] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// P3					
					dmx_buffer[6146+(3*bb)+1] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[6146+(3*bb)+2] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+(3*bb)+3] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// P4					
					dmx_buffer[9219+(3*bb)+1] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[9219+(3*bb)+2] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+(3*bb)+3] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);										
#endif	
//------------------------------------------------------------------------------					
#ifdef CT_DX224B					
// 	p1					
					dmx_buffer[3*bb+1] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+2] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+3] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// 	p2					
					dmx_buffer[3*bb+1+512] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+2+512] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+3+512] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// 	p3					
					dmx_buffer[3*bb+1+512*2] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+2+512*2] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+3+512*2] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// 	p4					
					dmx_buffer[3*bb+1+512*3] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+2+512*3] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+3+512*3] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// 	p5					
					dmx_buffer[3*bb+1+512*4] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+2+512*4] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+3+512*4] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// 	p6					
					dmx_buffer[3*bb+1+512*5] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+2+512*5] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+3+512*5] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
										
// p7					
					dmx_buffer[3073+3*bb+1] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+2] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+3] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// 	p8					
					dmx_buffer[3073+3*bb+1+512] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+2+512] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+3+512] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// 	p9					
					dmx_buffer[3073+3*bb+1+512*2] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+2+512*2] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+3+512*2] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// 	p10					
					dmx_buffer[3073+3*bb+1+512*3] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+2+512*3] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+3+512*3] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// 	p11					
					dmx_buffer[3073+3*bb+1+512*4] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+2+512*4] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+3+512*4] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// 	p12					
					dmx_buffer[3073+3*bb+1+512*5] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+2+512*5] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+3+512*5] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
													
// P13					
					dmx_buffer[6146+3*bb+1] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+2] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+3] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// 	p14					
					dmx_buffer[6146+3*bb+1+512] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+2+512] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+3+512] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// 	p15					
					dmx_buffer[6146+3*bb+1+512*2] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+2+512*2] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+3+512*2] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// 	p16				
					dmx_buffer[6146+3*bb+1+512*3] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+2+512*3] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+3+512*3] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// 	p17					
					dmx_buffer[6146+3*bb+1+512*4] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+2+512*4] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+3+512*4] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// 	p18					
					dmx_buffer[6146+3*bb+1+512*5] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+2+512*5] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+3+512*5] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
					
// P19				
					dmx_buffer[9219+3*bb+1] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+2] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+3] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);	

// 	p20					
					dmx_buffer[9219+3*bb+1+512] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+2+512] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+3+512] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// 	p21					
					dmx_buffer[9219+3*bb+1+512*2] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+2+512*2] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+3+512*2] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// 	p22				
					dmx_buffer[9219+3*bb+1+512*3] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+2+512*3] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+3+512*3] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// 	p23					
					dmx_buffer[9219+3*bb+1+512*4] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+2+512*4] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+3+512*4] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
// 	p24					
					dmx_buffer[9219+3*bb+1+512*5] = (unsigned char)( ((unsigned int)( next_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+2+512*5] = (unsigned char)( ((unsigned int)( next_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+3+512*5] = (unsigned char)( ((unsigned int)( next_b_pwm*(next_brightness+1)))>>3);
#endif					
				}											
				
				HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 0x00 ) ;	// force DAC = 0				
				HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_RESET) ;  //  PF13 = 0  ,0_10V CTRL = 0    		
      }			
		}
	  else if( next_program == 8 )  // can not run sd card program !  
		{				
//..........................................................................................					
			if( ch_mode == CH_1 )
			{					
				if( ( now_w_pwm < next_w_pwm ) && ( next_w_pwm != 255  )	)
				{	
					w_pwm_le_flag = 1 ; w_pwm_ge_flag = 0 ;
				}
				else if( ( now_w_pwm > next_w_pwm ) && ( next_w_pwm != 0  )	)
				{
					w_pwm_le_flag = 0 ; w_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_w_pwm == 0 )
					{	
						now_w_pwm = 0 ;
					}				
					if( next_w_pwm == 255 )
					{	
						now_w_pwm = 255 ;
					}					
					w_pwm_ge_flag = 0 ;
					w_pwm_le_flag = 0 ;	
				}
																			
				for( bb= 0 ;bb<512 ;bb= bb+1 )				
				{
//------------------------------------------------------------------------------					
#ifdef CT_DX24B														
// P1					
					dmx_buffer[bb+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// P2
					dmx_buffer[3073+bb+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// P3
					dmx_buffer[6146+bb+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// P4					
					dmx_buffer[9219+bb+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
#endif					
//------------------------------------------------------------------------------					
#ifdef CT_DX224B														
// 	p1					
					dmx_buffer[bb+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// 	p2					
					dmx_buffer[bb+1+512] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// 	p3					
					dmx_buffer[bb+1+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// 	p4					
					dmx_buffer[bb+1+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// 	p5					
					dmx_buffer[bb+1+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// 	p6					
					dmx_buffer[bb+1+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p7					
					dmx_buffer[3073+bb+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p8					
					dmx_buffer[3073+bb+1+512] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p9					
					dmx_buffer[3073+bb+1+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p10					
					dmx_buffer[3073+bb+1+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p11					
					dmx_buffer[3073+bb+1+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p12					
					dmx_buffer[3073+bb+1+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm )));			
// p13					
					dmx_buffer[6146+bb+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p14				
					dmx_buffer[6146+bb+1+512] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p15				
					dmx_buffer[6146+bb+1+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p16					
					dmx_buffer[6146+bb+1+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p17					
					dmx_buffer[6146+bb+1+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p18					
					dmx_buffer[6146+bb+1+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p19					
					dmx_buffer[9219+bb+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p20					
					dmx_buffer[9219+bb+1+512] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p21				
					dmx_buffer[9219+bb+1+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p22					
					dmx_buffer[9219+bb+1+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p23					
					dmx_buffer[9219+bb+1+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p24					
					dmx_buffer[9219+bb+1+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm )));
#endif										
//------------------------------------------------------------------------------										
				}	
				HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 0x00 ) ;	// force DAC = 0				
				HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_RESET) ;  //  PF13 = 0  ,0_10V CTRL = 0    						
      }	
//..........................................................................................		
			else if( (ch_mode == CH_2) || (ch_mode == CH_5) )
			{	
				//r_ch
				if( ( now_r_pwm < next_r_pwm ) && ( next_r_pwm != 255  )	)
				{	
					r_pwm_le_flag = 1 ; r_pwm_ge_flag = 0 ;
				}
				else if( ( now_r_pwm > next_r_pwm ) && ( next_r_pwm != 0  )	)
				{
					r_pwm_le_flag = 0 ; r_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_r_pwm == 0 )
					{	
						now_r_pwm = 0 ;
					}				
					if( next_r_pwm == 255 )
					{	
						now_r_pwm = 255 ;
					}					
					r_pwm_ge_flag = 0 ;
					r_pwm_le_flag = 0 ;	
				}		
				
				//g_ch
				if( ( now_g_pwm < next_g_pwm ) && ( next_g_pwm != 255  )	)
				{	
					g_pwm_le_flag = 1 ; g_pwm_ge_flag = 0 ;
				}
				else if( ( now_g_pwm > next_g_pwm ) && ( next_g_pwm != 0  )	)
				{
					g_pwm_le_flag = 0 ; g_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_g_pwm == 0 )
					{	
						now_g_pwm = 0 ;
					}				
					if( next_g_pwm == 255 )
					{	
						now_g_pwm = 255 ;
					}					
					g_pwm_ge_flag = 0 ;
					g_pwm_le_flag = 0 ;	
				}	
				
				for( bb= 0 ;bb<256 ;bb= bb+1 )											
				{
					if( ch_mode == CH_2 )
					{
//------------------------------------------------------------------------------										
#ifdef CT_DX24B						
// P1					
					dmx_buffer[(2*bb)+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3); // r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[(2*bb)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// P2					
					dmx_buffer[3073+(2*bb)+1]   = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[3073+(2*bb)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// P3					
					dmx_buffer[6146+(2*bb)+1]   = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[6146+(2*bb)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// P4					
					dmx_buffer[9219+(2*bb)+1]   = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[9219+(2*bb)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
#endif		
//------------------------------------------------------------------------------						
#ifdef CT_DX224B				
// 	p1					
					dmx_buffer[2*bb+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[2*bb+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// 	p2					
					dmx_buffer[2*bb+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[2*bb+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// 	p3					
					dmx_buffer[2*bb+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[2*bb+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// 	p4					
					dmx_buffer[2*bb+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[2*bb+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// 	p5					
					dmx_buffer[2*bb+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[2*bb+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// 	p6					
					dmx_buffer[2*bb+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[2*bb+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);														
// p7					
					dmx_buffer[3073+2*bb+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+2*bb+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p8					
					dmx_buffer[3073+2*bb+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+2*bb+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);					
// p9					
					dmx_buffer[3073+2*bb+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+2*bb+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p10					
					dmx_buffer[3073+2*bb+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+2*bb+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p11					
					dmx_buffer[3073+2*bb+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+2*bb+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p12					
					dmx_buffer[3073+2*bb+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+2*bb+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					
// p13					
					dmx_buffer[6146+2*bb+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+2*bb+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p14				
					dmx_buffer[6146+2*bb+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+2*bb+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);					
// p15				
					dmx_buffer[6146+2*bb+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+2*bb+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p16					
					dmx_buffer[6146+2*bb+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+2*bb+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p17					
					dmx_buffer[6146+2*bb+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+2*bb+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p18					
					dmx_buffer[6146+2*bb+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+2*bb+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);					
// p19					
					dmx_buffer[9219+2*bb+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+2*bb+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p20					
					dmx_buffer[9219+2*bb+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+2*bb+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);					
// p21				
					dmx_buffer[9219+2*bb+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+2*bb+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p22					
					dmx_buffer[9219+2*bb+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+2*bb+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p23					
					dmx_buffer[9219+2*bb+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+2*bb+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
// p24					
					dmx_buffer[9219+2*bb+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+2*bb+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);					
#endif
				 }	// end CH_2
				 else if( ch_mode == CH_5 )
         {
//------------------------------------------------------------------------------										
#ifdef CT_DX24B						
// P1					
					dmx_buffer[(2*bb)+1] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11); // r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[(2*bb)+2] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
// P2					
					dmx_buffer[3073+(2*bb)+1]   = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[3073+(2*bb)+2] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
// P3					
					dmx_buffer[6146+(2*bb)+1]   = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[6146+(2*bb)+2] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
// P4					
					dmx_buffer[9219+(2*bb)+1]   = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[9219+(2*bb)+2] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
#endif		
//------------------------------------------------------------------------------						
#ifdef CT_DX224B				
// 	p1					
					dmx_buffer[2*bb+1] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[2*bb+2] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
// 	p2					
					dmx_buffer[2*bb+1+512] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[2*bb+2+512] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
// 	p3					
					dmx_buffer[2*bb+1+512*2] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[2*bb+2+512*2] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
// 	p4					
					dmx_buffer[2*bb+1+512*3] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[2*bb+2+512*3] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
// 	p5					
					dmx_buffer[2*bb+1+512*4] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[2*bb+2+512*4] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
// 	p6					
					dmx_buffer[2*bb+1+512*5] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[2*bb+2+512*5] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);													
// p7					
					dmx_buffer[3073+2*bb+1] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[3073+2*bb+2] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
// p8					
					dmx_buffer[3073+2*bb+1+512] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[3073+2*bb+2+512] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);					
// p9					
					dmx_buffer[3073+2*bb+1+512*2] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[3073+2*bb+2+512*2] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
// p10					
					dmx_buffer[3073+2*bb+1+512*3] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[3073+2*bb+2+512*3] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
// p11					
					dmx_buffer[3073+2*bb+1+512*4] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[3073+2*bb+2+512*4] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
// p12					
					dmx_buffer[3073+2*bb+1+512*5] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[3073+2*bb+2+512*5] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
					
// p13					
					dmx_buffer[6146+2*bb+1] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[6146+2*bb+2] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
// p14				
					dmx_buffer[6146+2*bb+1+512] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[6146+2*bb+2+512] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);					
// p15				
					dmx_buffer[6146+2*bb+1+512*2] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[6146+2*bb+2+512*2] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
// p16					
					dmx_buffer[6146+2*bb+1+512*3] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[6146+2*bb+2+512*3] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
// p17					
					dmx_buffer[6146+2*bb+1+512*4] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[6146+2*bb+2+512*4] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
// p18					
					dmx_buffer[6146+2*bb+1+512*5] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[6146+2*bb+2+512*5] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);					
// p19					
					dmx_buffer[9219+2*bb+1] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[9219+2*bb+2] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
// p20					
					dmx_buffer[9219+2*bb+1+512] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[9219+2*bb+2+512] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);					
// p21				
					dmx_buffer[9219+2*bb+1+512*2] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[9219+2*bb+2+512*2] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
// p22					
					dmx_buffer[9219+2*bb+1+512*3] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[9219+2*bb+2+512*3] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
// p23					
					dmx_buffer[9219+2*bb+1+512*4] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[9219+2*bb+2+512*4] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);
// p24					
					dmx_buffer[9219+2*bb+1+512*5] = (unsigned char)( (unsigned long)( (255-now_r_pwm)*(now_g_pwm+1)*(next_brightness+1)) >>11);
					dmx_buffer[9219+2*bb+2+512*5] = (unsigned char)( (unsigned long)( now_r_pwm*(now_g_pwm+1)*(next_brightness+1))   >>11);					
#endif					 					 
				 }	// end CH_5
			  }	// end for				
				HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 0x00 ) ;	// force DAC = 0				
				HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_RESET) ;  //  PF13 = 0  ,0_10V CTRL = 0    		
      }	
//..........................................................................................		
			else if( ch_mode == CH_3 )
			{				
				//r_ch
				if( ( now_r_pwm < next_r_pwm ) && ( next_r_pwm != 255  )	)
				{	
					r_pwm_le_flag = 1 ; r_pwm_ge_flag = 0 ;
				}
				else if( ( now_r_pwm > next_r_pwm ) && ( next_r_pwm != 0  )	)
				{
					r_pwm_le_flag = 0 ; r_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_r_pwm == 0 )
					{	
						now_r_pwm = 0 ;
					}				
					if( next_r_pwm == 255 )
					{	
						now_r_pwm = 255 ;
					}					
					r_pwm_ge_flag = 0 ;
					r_pwm_le_flag = 0 ;	
				}	
				
				//g_ch
				if( ( now_g_pwm < next_g_pwm ) && ( next_g_pwm != 255  )	)
				{	
					g_pwm_le_flag = 1 ; g_pwm_ge_flag = 0 ;
				}
				else if( ( now_g_pwm > next_g_pwm ) && ( next_g_pwm != 0  )	)
				{
					g_pwm_le_flag = 0 ; g_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_g_pwm == 0 )
					{	
						now_g_pwm = 0 ;
					}				
					if( next_g_pwm == 255 )
					{	
						now_g_pwm = 255 ;
					}					
					g_pwm_ge_flag = 0 ;
					g_pwm_le_flag = 0 ;	
				}		
				
				//b_ch
				if( ( now_b_pwm < next_b_pwm ) && ( next_b_pwm != 255  )	)
				{	
					b_pwm_le_flag = 1 ; b_pwm_ge_flag = 0 ;
				}
				else if( ( now_b_pwm > next_b_pwm ) && ( next_b_pwm != 0  )	)
				{
					b_pwm_le_flag = 0 ; b_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_b_pwm == 0 )
					{	
						now_b_pwm = 0 ;
					}				
					if( next_b_pwm == 255 )
					{	
						now_b_pwm = 255 ;
					}					
					b_pwm_ge_flag = 0 ;
					b_pwm_le_flag = 0 ;	
				}		
	
				for( bb= 0 ;bb<170 ;bb= bb+1 )					
				{
//------------------------------------------------------------------------------																
#ifdef CT_DX24B	
// P1					
					dmx_buffer[(3*bb)+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3); // r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[(3*bb)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[(3*bb)+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// P2					
					dmx_buffer[3073+(3*bb)+1]   = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[3073+(3*bb)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+(3*bb)+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// P3					
					dmx_buffer[6146+(3*bb)+1]   = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[6146+(3*bb)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+(3*bb)+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// P4					
					dmx_buffer[9219+(3*bb)+1]   = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[9219+(3*bb)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+(3*bb)+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);					
#endif	
//------------------------------------------------------------------------------											
#ifdef CT_DX224B																									
// 	p1					
					dmx_buffer[3*bb+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p2					
					dmx_buffer[3*bb+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+3+512] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p3					
					dmx_buffer[3*bb+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+3+512*2] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p4					
					dmx_buffer[3*bb+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+3+512*3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p5					
					dmx_buffer[3*bb+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+3+512*4] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p6					
					dmx_buffer[3*bb+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3*bb+3+512*5] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
										
// p7					
					dmx_buffer[3073+3*bb+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p8					
					dmx_buffer[3073+3*bb+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+3+512] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p9					
					dmx_buffer[3073+3*bb+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+3+512*2] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p10					
					dmx_buffer[3073+3*bb+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+3+512*3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p11					
					dmx_buffer[3073+3*bb+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+3+512*4] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p12					
					dmx_buffer[3073+3*bb+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+3*bb+3+512*5] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);													
// P13					
					dmx_buffer[6146+3*bb+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p14					
					dmx_buffer[6146+3*bb+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+3+512] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p15					
					dmx_buffer[6146+3*bb+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+3+512*2] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p16				
					dmx_buffer[6146+3*bb+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+3+512*3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p17					
					dmx_buffer[6146+3*bb+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+3+512*4] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p18					
					dmx_buffer[6146+3*bb+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+3*bb+3+512*5] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);					
// P19				
					dmx_buffer[9219+3*bb+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);	
// 	p20					
					dmx_buffer[9219+3*bb+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+3+512] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p21					
					dmx_buffer[9219+3*bb+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+3+512*2] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p22				
					dmx_buffer[9219+3*bb+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+3+512*3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p23					
					dmx_buffer[9219+3*bb+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+3+512*4] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
// 	p24					
					dmx_buffer[9219+3*bb+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+3*bb+3+512*5] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
#endif	
				}	
				HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 0x00 ) ;	// force DAC = 0				
				HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_RESET) ;  //  PF13 = 0  ,0_10V CTRL = 0    		
      }	
//..........................................................................................		
			else if( ch_mode == CH_4 )
			{
				//r_ch
				if( ( now_r_pwm < next_r_pwm ) && ( next_r_pwm != 255  )	)
				{	
					r_pwm_le_flag = 1 ; r_pwm_ge_flag = 0 ;
				}
				else if( ( now_r_pwm > next_r_pwm ) && ( next_r_pwm != 0  )	)
				{
					r_pwm_le_flag = 0 ; r_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_r_pwm == 0 )
					{	
						now_r_pwm = 0 ;
					}				
					if( next_r_pwm == 255 )
					{	
						now_r_pwm = 255 ;
					}					
					r_pwm_ge_flag = 0 ;
					r_pwm_le_flag = 0 ;	
				}		
				
				//g_ch
				if( ( now_g_pwm < next_g_pwm ) && ( next_g_pwm != 255  )	)
				{	
					g_pwm_le_flag = 1 ; g_pwm_ge_flag = 0 ;
				}
				else if( ( now_g_pwm > next_g_pwm ) && ( next_g_pwm != 0  )	)
				{
					g_pwm_le_flag = 0 ; g_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_g_pwm == 0 )
					{	
						now_g_pwm = 0 ;
					}				
					if( next_g_pwm == 255 )
					{	
						now_g_pwm = 255 ;
					}					
					g_pwm_ge_flag = 0 ;
					g_pwm_le_flag = 0 ;	
				}	
				
				//b_ch
				if( ( now_b_pwm < next_b_pwm ) && ( next_b_pwm != 255  )	)
				{	
					b_pwm_le_flag = 1 ; b_pwm_ge_flag = 0 ;
				}
				else if( ( now_b_pwm > next_b_pwm ) && ( next_b_pwm != 0  )	)
				{
					b_pwm_le_flag = 0 ; b_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_b_pwm == 0 )
					{	
						now_b_pwm = 0 ;
					}				
					if( next_b_pwm == 255 )
					{	
						now_b_pwm = 255 ;
					}					
					b_pwm_ge_flag = 0 ;
					b_pwm_le_flag = 0 ;	
				}		
				// w_ch
				if( ( now_w_pwm < next_w_pwm ) && ( next_w_pwm != 255  )	)
				{	
					w_pwm_le_flag = 1 ; w_pwm_ge_flag = 0 ;
				}
				else if( ( now_w_pwm > next_w_pwm ) && ( next_w_pwm != 0  )	)
				{
					w_pwm_le_flag = 0 ; w_pwm_ge_flag = 1 ;
				}
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_w_pwm == 0 )
					{	
						now_w_pwm = 0 ;
					}				
					if( next_w_pwm == 255 )
					{	
						now_w_pwm = 255 ;
					}					
					w_pwm_ge_flag = 0 ;
					w_pwm_le_flag = 0 ;	
				}		
				for( bb= 0 ;bb<128 ;bb= bb+1 )
				{					
//------------------------------------------------------------------------------																
#ifdef CT_DX24B						
// P1					
					dmx_buffer[(4*bb)+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3); // r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[(4*bb)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[(4*bb)+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[(4*bb)+4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// P2					
					dmx_buffer[3073+(4*bb)+1]   = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[3073+(4*bb)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+(4*bb)+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+(4*bb)+4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// P3					
					dmx_buffer[6146+(4*bb)+1]   = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[6146+(4*bb)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+(4*bb)+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+(4*bb)+4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// P4					
					dmx_buffer[9219+(4*bb)+1]   = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);// r,g,b 不用緩衝 ==> add 緩衝
					dmx_buffer[9219+(4*bb)+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+(4*bb)+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+(4*bb)+4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);				
#endif					
//------------------------------------------------------------------------------											
#ifdef CT_DX224B					
// 	p1					
					dmx_buffer[4*bb+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*bb+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*bb+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*bb+4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p2					
					dmx_buffer[4*bb+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*bb+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*bb+3+512] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*bb+4+512] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p3					
					dmx_buffer[4*bb+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*bb+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*bb+3+512*2] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*bb+4+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p4					
					dmx_buffer[4*bb+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*bb+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*bb+3+512*3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*bb+4+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p5					
					dmx_buffer[4*bb+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*bb+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*bb+3+512*4] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*bb+4+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p6					
					dmx_buffer[4*bb+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*bb+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*bb+3+512*5] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[4*bb+4+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);										
// p7					
					dmx_buffer[3073+4*bb+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*bb+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*bb+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*bb+4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p8					
					dmx_buffer[3073+4*bb+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*bb+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*bb+3+512] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*bb+4+512] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p9					
					dmx_buffer[3073+4*bb+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*bb+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*bb+3+512*2] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*bb+4+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p10					
					dmx_buffer[3073+4*bb+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*bb+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*bb+3+512*3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*bb+4+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p11					
					dmx_buffer[3073+4*bb+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*bb+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*bb+3+512*4] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*bb+4+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p12					
					dmx_buffer[3073+4*bb+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*bb+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[3073+4*bb+3+512*5] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);													
					dmx_buffer[3073+4*bb+4+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);													
// P13					
					dmx_buffer[6146+4*bb+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*bb+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*bb+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*bb+4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p14					
					dmx_buffer[6146+4*bb+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*bb+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*bb+3+512] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*bb+4+512] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p15					
					dmx_buffer[6146+4*bb+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*bb+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*bb+3+512*2] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*bb+4+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p16				
					dmx_buffer[6146+4*bb+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*bb+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*bb+3+512*3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*bb+4+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p17					
					dmx_buffer[6146+4*bb+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*bb+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*bb+3+512*4] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*bb+4+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p18					
					dmx_buffer[6146+4*bb+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*bb+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[6146+4*bb+3+512*5] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);					
					dmx_buffer[6146+4*bb+4+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);					
// P19				
					dmx_buffer[9219+4*bb+1] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*bb+2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*bb+3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);	
					dmx_buffer[9219+4*bb+4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);	
// 	p20					
					dmx_buffer[9219+4*bb+1+512] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*bb+2+512] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*bb+3+512] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*bb+4+512] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p21					
					dmx_buffer[9219+4*bb+1+512*2] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*bb+2+512*2] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*bb+3+512*2] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*bb+4+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p22				
					dmx_buffer[9219+4*bb+1+512*3] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*bb+2+512*3] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*bb+3+512*3] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*bb+4+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p23					
					dmx_buffer[9219+4*bb+1+512*4] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*bb+2+512*4] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*bb+3+512*4] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*bb+4+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
// 	p24					
					dmx_buffer[9219+4*bb+1+512*5] = (unsigned char)( ((unsigned int)( now_r_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*bb+2+512*5] = (unsigned char)( ((unsigned int)( now_g_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*bb+3+512*5] = (unsigned char)( ((unsigned int)( now_b_pwm*(next_brightness+1)))>>3);
					dmx_buffer[9219+4*bb+4+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm*(next_brightness+1)))>>3);
#endif					
				}	
				HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 0x00 ) ;	// force DAC = 0				
				HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_RESET) ;  //  PF13 = 0  ,0_10V CTRL = 0    		
			}	
			 // for DIM-1
			else if(  ch_mode == 0x00  )
			{		
    		// set one time flag 
				if( ( now_w_pwm < next_w_pwm ) && ( next_w_pwm != 255  ) && ( identify == 0	) )
				{	
					w_pwm_le_flag = 1 ; w_pwm_ge_flag = 0 ;
					HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_RESET) ;  //  PTF13 = 0 ,0_10V CTRL = 0 																								
				}
				else if( ( now_w_pwm > next_w_pwm ) && ( next_w_pwm != 0  ) && ( identify == 0	) )
				{
					w_pwm_le_flag = 0 ; w_pwm_ge_flag = 1 ;
					HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_RESET) ;  //  PTF13 = 0 ,0_10V CTRL = 0 																			
				}
				else if( ( now_w_pwm == next_w_pwm ) && ( next_w_pwm != 0  )	)			
						HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_RESET) ;  //  PF13 = 0 ,0_10V CTRL = 0 				
				
				else // now_w_pwm == next_w_pwm or next_w_pwm == 0
				{	
					if( next_w_pwm == 0 )
					{	
						HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_SET) ;  //  PF13 = 1 ,0_10V CTRL = 1 
						now_w_pwm = 0 ;
					}
					else if( next_w_pwm == 255 )
					{	
						HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_RESET) ;  //  PF13 = 0 ,0_10V CTRL = 0 						
						now_w_pwm = 255 ;
					}
					else
					{		
						HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_RESET) ;  //  PF13 = 0 ,0_10V CTRL = 0 						
					}					
					w_pwm_ge_flag = 0 ;
					w_pwm_le_flag = 0 ;	
				}
				HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, tabel_10v_1[7][now_w_pwm] ) ;	
				

				for( bb= 0 ;bb<512 ;bb= bb+1 )				
				{
//------------------------------------------------------------------------------					
#ifdef CT_DX24B														
// P1					
//			dmx_buffer[bb+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// P2
					dmx_buffer[3073+bb+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// P3
					dmx_buffer[6146+bb+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// P4					
					dmx_buffer[9219+bb+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
#endif					
//------------------------------------------------------------------------------					
#ifdef CT_DX224B														
// 	p1					
//			dmx_buffer[bb+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// 	p2					
//			dmx_buffer[bb+1+512] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// 	p3					
//			dmx_buffer[bb+1+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// 	p4					
//			dmx_buffer[bb+1+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// 	p5					
//			dmx_buffer[bb+1+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// 	p6					
//			dmx_buffer[bb+1+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p7					
					dmx_buffer[3073+bb+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p8					
					dmx_buffer[3073+bb+1+512] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p9					
					dmx_buffer[3073+bb+1+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p10					
					dmx_buffer[3073+bb+1+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p11					
					dmx_buffer[3073+bb+1+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p12					
					dmx_buffer[3073+bb+1+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm )));			
// p13					
					dmx_buffer[6146+bb+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p14				
					dmx_buffer[6146+bb+1+512] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p15				
					dmx_buffer[6146+bb+1+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p16					
					dmx_buffer[6146+bb+1+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p17					
					dmx_buffer[6146+bb+1+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p18					
					dmx_buffer[6146+bb+1+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p19					
					dmx_buffer[9219+bb+1] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p20					
					dmx_buffer[9219+bb+1+512] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p21				
					dmx_buffer[9219+bb+1+512*2] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p22					
					dmx_buffer[9219+bb+1+512*3] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p23					
					dmx_buffer[9219+bb+1+512*4] = (unsigned char)( ((unsigned int)( now_w_pwm )));
// p24					
					dmx_buffer[9219+bb+1+512*5] = (unsigned char)( ((unsigned int)( now_w_pwm )));
#endif										
//------------------------------------------------------------------------------										
				}	
				
      }							
 		}				
	}
  else if ( output_enable == 0 )			
  {
		// Relay ctrl off 
		//HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_RESET); // PF14 = 0 						

		/*
		for( bb= 0 ;bb<512 ;bb= bb+1 ) // for 1 ~ 4ch all off
	  {			
			dmx_buffer[bb] = 0x00 ;								
		}	
		*/	
	}			
			
}


static void load_speed(void)  // 設定下一個要輸出的speed 種類( manual , timer1 or timer2 )
{	
	if( ui_control_mode == 0 ) // pannel mode
	{
		next_speed = d_10 ;	
	}
}

static void load_brightness(void) /// 設定下一個要輸出 brightness 種類( manual , timer1 or timer2 )
{		
	if( ui_control_mode == 0 )// pannel mode
	{
		next_brightness =  d_1_temp ;	
	}	
}

static void mode1_output(void)  // 設定下一個要輸出的program 種類( manual , timer1 or timer2 )
{
	uint32_t  ddd ;
//====== check auto mode switch =====================
	//uart2_busy = 1 ;
	if( (holiday_sw == 0x01) && (normalday_sw == 0x01) ) // timer2-sw on ,timer1-sw on
	{	
		if( holiday_flag == 1  )  // 
		{
			output_enable = 0x01 ;   // 		
			
			if( ch_mode == 0x00 )HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_RESET) ;  //  PF13 = 0 ,0_10V CTRL = 0								
			HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_SET); // PF14 = 1 	,// Relay ctrl on 								
			next_program = Auto[2].pgm ;
			next_brightness = Auto[2].brightness ;
			next_speed = Auto[2].speed ;
			if( next_program <= 0x08 )
			{	
				next_r_pwm = Auto[2].r_pwm ;
				next_g_pwm = Auto[2].g_pwm ;
				next_b_pwm = Auto[2].b_pwm ;	
				next_w_pwm = Auto[2].w_pwm ;	
				now_r_pwm = next_r_pwm ;
				now_g_pwm = next_g_pwm ;
				now_b_pwm = next_b_pwm ;
				now_w_pwm = next_w_pwm ;
				r_pwm_ge_flag = 0 ;
				r_pwm_le_flag = 0 ;					
				g_pwm_ge_flag = 0 ;
				g_pwm_le_flag = 0 ;					
				b_pwm_ge_flag = 0 ;
				b_pwm_le_flag = 0 ;					
				w_pwm_ge_flag = 0 ;
				w_pwm_le_flag = 0 ;									
			}										
			load_speed() ; // load_speed & load_brightness 要有時間差否則前面一組命令,燈具會收不到
			load_brightness();
			load_pgm() ; // auto mode run program		
			M_tx_flag = 1 ; // 立即傳送同步通信訊息旗標 = 1															
			file_int_flag = 1 ; 			
		}
		else if( ( holiday_flag == 0 )&& (normalday_flag == 1 ) )
		{
			output_enable = 0x01 ;   //  	
			
			if( ch_mode == 0x00 )HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_RESET) ;  //  PF13 = 0 ,0_10V CTRL = 0								
			HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_SET); // PF14 = 1 ,// Relay ctrl on						
			
			next_program = Auto[1].pgm ;
			next_brightness = Auto[1].brightness ;
			next_speed = Auto[1].speed ;
			if( next_program <= 0x08 )
			{	
				next_r_pwm = Auto[1].r_pwm ;
				next_g_pwm = Auto[1].g_pwm ;
				next_b_pwm = Auto[1].b_pwm ;		
				next_w_pwm = Auto[1].w_pwm ;	
				now_r_pwm = next_r_pwm ;
				now_g_pwm = next_g_pwm ;
				now_b_pwm = next_b_pwm ;
				now_w_pwm = next_w_pwm ;
				r_pwm_ge_flag = 0 ;
				r_pwm_le_flag = 0 ;					
				g_pwm_ge_flag = 0 ;
				g_pwm_le_flag = 0 ;					
				b_pwm_ge_flag = 0 ;
				b_pwm_le_flag = 0 ;					
				w_pwm_ge_flag = 0 ;
				w_pwm_le_flag = 0 ;					
			}																			
			load_speed() ; // load_speed & load_brightness 要有時間差否則前面一組命令,燈具會收不到
			load_brightness();
			load_pgm() ; // auto mode run program	
			M_tx_flag = 1 ; // 立即傳送同步通信訊息旗標 = 1															
			file_int_flag = 1 ; 
		}
		else if(	( holiday_flag == 0 ) && ( normalday_flag == 0 ) ) 
		{
			output_enable = 0x00 ;   //
			// Relay ctrl off 
			HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_RESET); // PF14 = 0 						
		}		
	}																			
	else if( (holiday_sw == 0) && (normalday_sw == 0x01 ) ) // timer2-sw off ,timer1-sw on 
	{			
		if( normalday_flag == 1 ) // 依時段來判讀是否要輸出
		{
			output_enable = 0x01 ;  
			
			if( ch_mode == 0x00 )HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_RESET) ;  //  PF13 = 0 ,0_10V CTRL = 0								
			HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_SET); // PB14 = 1 	,// Relay ctrl on					
		
			next_program = Auto[1].pgm ;
			next_brightness = Auto[1].brightness ;
			next_speed = Auto[1].speed ;
			if( next_program <= 0x08 )
			{	
				next_r_pwm = Auto[1].r_pwm ;
				next_g_pwm = Auto[1].g_pwm ;
				next_b_pwm = Auto[1].b_pwm ;									
				next_w_pwm = Auto[1].w_pwm ;
				now_r_pwm = next_r_pwm ;
				now_g_pwm = next_g_pwm ;
				now_b_pwm = next_b_pwm ;
				now_w_pwm = next_w_pwm ;
				r_pwm_ge_flag = 0 ;
				r_pwm_le_flag = 0 ;					
				g_pwm_ge_flag = 0 ;
				g_pwm_le_flag = 0 ;					
				b_pwm_ge_flag = 0 ;
				b_pwm_le_flag = 0 ;					
				w_pwm_ge_flag = 0 ;
				w_pwm_le_flag = 0 ;					
			}	
			load_speed() ; // load_speed & load_brightness 要有時間差否則前面一組命令,燈具會收不到
			load_brightness();	
			load_pgm() ; // auto mode run program	
			M_tx_flag = 1 ; // 立即傳送同步通信訊息旗標 = 1															
			file_int_flag = 1 ; 			
		}
		else if( normalday_flag == 0 ) 
		{
			output_enable = 0x00 ;   		
			// Relay ctrl off 
			HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_RESET); // PF14 = 0 			
		}		
				
	}
	else if( (holiday_sw == 1) && (normalday_sw == 0x00 ) ) // timer2-sw on ,timer1-sw off 
	{	
		if( holiday_flag == 1 )  
		{
			output_enable = 0x01 ;   
						 
			if( ch_mode == 0x00 )HAL_GPIO_WritePin(GPIOF, GPIO_PIN_13,GPIO_PIN_RESET) ;  //  PF13 = 0 ,0_10V CTRL = 0								
			HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_SET); // PF14 = 1 ,// Relay ctrl on						

			next_program = Auto[2].pgm ;
			next_brightness = Auto[2].brightness ;
			next_speed = Auto[2].speed ;
			if( next_program <= 0x08 )
			{	
				next_r_pwm = Auto[2].r_pwm ;
				next_g_pwm = Auto[2].g_pwm ;
				next_b_pwm = Auto[2].b_pwm ;
				next_w_pwm = Auto[2].w_pwm ;
				now_r_pwm = next_r_pwm ;
				now_g_pwm = next_g_pwm ;
				now_b_pwm = next_b_pwm ;
				now_w_pwm = next_w_pwm ;
				r_pwm_ge_flag = 0 ;
				r_pwm_le_flag = 0 ;					
				g_pwm_ge_flag = 0 ;
				g_pwm_le_flag = 0 ;					
				b_pwm_ge_flag = 0 ;
				b_pwm_le_flag = 0 ;					
				w_pwm_ge_flag = 0 ;
				w_pwm_le_flag = 0 ;					
			}		
			load_speed() ; // load_speed & load_brightness 要有時間差否則前面一組命令,燈具會收不到
			load_brightness();
			load_pgm() ; // auto mode run program	
			M_tx_flag = 1 ; // 立即傳送同步通信訊息旗標 = 1															
			file_int_flag = 1 ; 
		}		
		else if( holiday_flag == 0 ) 
		{
			output_enable = 0x00 ; 
			// Relay ctrl off 
			HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_RESET); // PF14 = 0 
			
		}							
	}																				
	else if( (holiday_sw == 0) && (normalday_sw == 0x00 ) ) // timer2-sw off ,timer1-sw off 
  {
		output_enable = 0x00 ; 
		// Relay ctrl off 
		HAL_GPIO_WritePin(GPIOF, GPIO_PIN_14, GPIO_PIN_RESET); // PF14 = 0 		
	}	
	//auto_edit_flag = 0 ;
	//uart2_busy = 0 ;
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
 while(1) ;
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{ 
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     tex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
