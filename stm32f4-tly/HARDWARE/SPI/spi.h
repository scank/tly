#ifndef __SPI_H
#define __SPI_H
#include "sys.h"
//////////////////////////////////////////////////////////////////////////////////	 
//鏈▼搴忓彧渚涘涔犱娇鐢紝鏈粡浣滆€呰鍙紝涓嶅緱鐢ㄤ簬鍏跺畠浠讳綍鐢ㄩ€�
//Mini STM32寮€鍙戞澘
//SPI 椹卞姩鍑芥暟	   
//姝ｇ偣鍘熷瓙@ALIENTEK
//鎶€鏈鍧�:www.openedv.com
//淇敼鏃ユ湡:2010/6/13 
//鐗堟湰锛歏1.0
//鐗堟潈鎵€鏈夛紝鐩楃増蹇呯┒銆�
//Copyright(C) 姝ｇ偣鍘熷瓙 2009-2019
//All rights reserved
////////////////////////////////////////////////////////////////////////////////// 	  

 
 				  	    													  
void SPI2_Init(void);			 //鍒濆鍖朣PI鍙�
void SPI2_SetSpeed(u8 SpeedSet); //璁剧疆SPI閫熷害   
u8 SPI2_ReadWriteByte(u8 TxData);//SPI鎬荤嚎璇诲啓涓€涓瓧鑺�
		 
void SPI1_Init(void);			 //鍒濆鍖朣PI鍙�
void SPI1_SetSpeed(u8 SpeedSet); //璁剧疆SPI閫熷害   
u8 SPI1_ReadWriteByte(u8 TxData);//SPI鎬荤嚎璇诲啓涓€涓瓧鑺� 
		 
		 
#endif

