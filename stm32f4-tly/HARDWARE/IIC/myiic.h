#ifndef __IOI2C_H
#define __IOI2C_H
#include "stm32f4xx.h"

//IO鍙ｆ搷浣滃畯瀹氫箟
#define BITBAND(addr, bitnum) ((addr & 0xF0000000)+0x2000000+((addr &0xFFFFF)<<5)+(bitnum<<2)) 
#define MEM_ADDR(addr)  *((volatile unsigned long  *)(addr)) 
#define BIT_ADDR(addr, bitnum)   MEM_ADDR(BITBAND(addr, bitnum))  

//IO鍙ｅ湴鍧€鏄犲皠
#define GPIOA_ODR_Addr    (GPIOA_BASE+20) //0x40020014
#define GPIOB_ODR_Addr    (GPIOB_BASE+20) //0x40020414 
#define GPIOC_ODR_Addr    (GPIOC_BASE+20) //0x40020814 
#define GPIOD_ODR_Addr    (GPIOD_BASE+20) //0x40020C14 
#define GPIOE_ODR_Addr    (GPIOE_BASE+20) //0x40021014 
#define GPIOF_ODR_Addr    (GPIOF_BASE+20) //0x40021414    
#define GPIOG_ODR_Addr    (GPIOG_BASE+20) //0x40021814   
#define GPIOH_ODR_Addr    (GPIOH_BASE+20) //0x40021C14    
#define GPIOI_ODR_Addr    (GPIOI_BASE+20) //0x40022014     

#define GPIOA_IDR_Addr    (GPIOA_BASE+16) //0x40020010 
#define GPIOB_IDR_Addr    (GPIOB_BASE+16) //0x40020410 
#define GPIOC_IDR_Addr    (GPIOC_BASE+16) //0x40020810 
#define GPIOD_IDR_Addr    (GPIOD_BASE+16) //0x40020C10 
#define GPIOE_IDR_Addr    (GPIOE_BASE+16) //0x40021010 
#define GPIOF_IDR_Addr    (GPIOF_BASE+16) //0x40021410 
#define GPIOG_IDR_Addr    (GPIOG_BASE+16) //0x40021810 
#define GPIOH_IDR_Addr    (GPIOH_BASE+16) //0x40021C10 
#define GPIOI_IDR_Addr    (GPIOI_BASE+16) //0x40022010 

#define PCout(n)   BIT_ADDR(GPIOC_ODR_Addr,n)  //杈撳嚭 
#define PCin(n)    BIT_ADDR(GPIOC_IDR_Addr,n)  //杈撳叆 

#define PBout(n)   BIT_ADDR(GPIOB_ODR_Addr,n)  //杈撳嚭 
#define PBin(n)    BIT_ADDR(GPIOB_IDR_Addr,n)  //杈撳叆 
   	   		   
//IO鏂瑰悜璁剧疆
#define SDA_IN()  {GPIOB->MODER &= ~(3 << (11 * 2));}  // (MODER bit = 00)
#define SDA_OUT() {GPIOB->MODER &= ~(3 << (11 * 2)); GPIOB->MODER |= (1 << (11 * 2));}// (MODER bit = 01)


//IO鎿嶄綔鍑芥暟	 
#define IIC_SCL    PBout(10) //SCL
#define IIC_SDA    PBout(11) //SDA	 
#define READ_SDA   PBin(11)  //杈撳叆SDA 


/************other iic************************/
#define CLI()      __set_PRIMASK(1)  
#define SEI()      __set_PRIMASK(0)

#define BYTE0(dwTemp)       (*(char *)(&dwTemp))
#define BYTE1(dwTemp)       (*((char *)(&dwTemp) + 1))
#define BYTE2(dwTemp)       (*((char *)(&dwTemp) + 2))
#define BYTE3(dwTemp)       (*((char *)(&dwTemp) + 3))

#define true 1
#define false 0

#define TRUE  0
#define FALSE -1

#define IIC_RCC       RCC_AHB1Periph_GPIOB
#define IIC_GPIO      GPIOB
#define SCL_PIN       GPIO_Pin_10
#define SDA_PIN       GPIO_Pin_11

#define SCL_H         GPIOB->BSRRH  = GPIO_Pin_10 		 /* GPIO_SetBits(GPIOB , GPIO_Pin_10)   */
#define SCL_L         GPIOB->BSRRL  = GPIO_Pin_10 /* GPIO_ResetBits(GPIOB , GPIO_Pin_10) */

#define SDA_H         GPIOB->BSRRH = GPIO_Pin_11 		 /* GPIO_SetBits(GPIOB , GPIO_Pin_11)   */
#define SDA_L         GPIOB->BSRRL  = GPIO_Pin_11 /* GPIO_ResetBits(GPIOB , GPIO_Pin_11) */

#define SCL_read      GPIOB->IDR  & GPIO_Pin_10 /* GPIO_ReadInputDataBit(GPIOB , GPIO_Pin_10) */
#define SDA_read      GPIOB->IDR  & GPIO_Pin_11 /* GPIO_ReadInputDataBit(GPIOB , GPIO_Pin_11) */


//0琛ㄧず鍐�
#define	I2C_Direction_Trans   0
//锛戣〃绀鸿
#define	I2C_Direction_Rec      1	 
/************other iic end***********************************/

//IIC鎵€鏈夋搷浣滃嚱鏁�
void IIC_Init(void);                //鍒濆鍖朓IC鐨処O鍙�				 
void IIC_Start(void);				//鍙戦€両IC寮€濮嬩俊鍙�
void IIC_Stop(void);	  			//鍙戦€両IC鍋滄淇″彿
void IIC_Send_Byte(u8 txd);			//IIC鍙戦€佷竴涓瓧鑺�
u8 IIC_Read_Byte(unsigned char ack);//IIC璇诲彇涓€涓瓧鑺�
u8 IIC_Wait_Ack(void); 				//IIC绛夊緟ACK淇″彿
void IIC_Ack(void);					//IIC鍙戦€丄CK淇″彿
void IIC_NAck(void);				//IIC涓嶅彂閫丄CK淇″彿

void IIC_Write_One_Byte(u8 daddr,u8 addr,u8 data);
u8 IIC_Read_One_Byte(u8 daddr,u8 addr);	 
unsigned char I2C_Readkey(unsigned char I2C_Addr);

unsigned char I2C_ReadOneByte(unsigned char I2C_Addr,unsigned char addr);
unsigned char IICwriteByte(unsigned char dev, unsigned char reg, unsigned char data);
u8 IICwriteBytes(u8 dev, u8 reg, u8 length, u8* data);
u8 IICwriteBits(u8 dev,u8 reg,u8 bitStart,u8 length,u8 data);
u8 IICwriteBit(u8 dev,u8 reg,u8 bitNum,u8 data);
u8 IICreadBytes(u8 dev, u8 reg, u8 length, u8 *data);
u8 IICreadByte(u8 dev, u8 reg, u8 *data);

/************other iic************************/
uint8_t i2cWriteBuffer(uint8_t addr_, uint8_t reg_, uint8_t len_, uint8_t *data);
uint8_t i2cWrite(uint8_t addr_, uint8_t reg_, uint8_t data);
uint8_t i2cRead(uint8_t addr_, uint8_t reg_, uint8_t len, uint8_t* buf);
void I2c_Init(void);
uint16_t i2cGetErrorCounter(void);
static void i2cUnstick(void);

int8_t i2cwrite(uint8_t addr, uint8_t reg, uint8_t len, uint8_t * data);
int8_t i2cread(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *buf);



/************other iic end***********************************/

#endif

//------------------End of File----------------------------
