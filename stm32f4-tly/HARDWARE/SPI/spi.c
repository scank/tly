#include "spi.h"

#define SPI_WAIT_TIMEOUT ((u32)100000)
//SPI口初始化
//这里针是对SPI2的初始化
SPI_InitTypeDef SPI2_InitStructure;
//这里针是对SPI1的初始化
SPI_InitTypeDef SPI1_InitStructure;

static u8 spi_wait_flag(SPI_TypeDef *spi, uint16_t flag)
{
    u32 timeout;

    timeout = SPI_WAIT_TIMEOUT;
    while (SPI_I2S_GetFlagStatus(spi, flag) == RESET)
    {
        if (timeout == 0)
            return 0;
        timeout--;
    }
    return 1;
}

void SPI2_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB,
                           ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_SPI2, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;//复用推挽输出
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    GPIO_PinAFConfig(GPIOB, GPIO_PinSource13, GPIO_AF_SPI2);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource14, GPIO_AF_SPI2);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource15, GPIO_AF_SPI2);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_SetBits(GPIOA, GPIO_Pin_2);
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    SPI2_InitStructure.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
    SPI2_InitStructure.SPI_Mode = SPI_Mode_Master;
    SPI2_InitStructure.SPI_DataSize = SPI_DataSize_8b;
    SPI2_InitStructure.SPI_CPOL = SPI_CPOL_High;
    SPI2_InitStructure.SPI_CPHA = SPI_CPHA_2Edge;
    SPI2_InitStructure.SPI_NSS = SPI_NSS_Soft;
    SPI2_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_256;
    SPI2_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;
    SPI2_InitStructure.SPI_CRCPolynomial = 7;
    SPI_Init(SPI2, &SPI2_InitStructure);
    SPI_Cmd(SPI2, ENABLE);
}

void SPI1_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SPI1, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource5, GPIO_AF_SPI1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource6, GPIO_AF_SPI1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource7, GPIO_AF_SPI1);

    SPI1_InitStructure.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
    SPI1_InitStructure.SPI_Mode = SPI_Mode_Master;
    SPI1_InitStructure.SPI_DataSize = SPI_DataSize_8b;
    SPI1_InitStructure.SPI_CPOL = SPI_CPOL_High;
    SPI1_InitStructure.SPI_CPHA = SPI_CPHA_2Edge;
    SPI1_InitStructure.SPI_NSS = SPI_NSS_Soft;
    SPI1_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_256;
    SPI1_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;
    SPI1_InitStructure.SPI_CRCPolynomial = 7;
    SPI_Init(SPI1, &SPI1_InitStructure);
    SPI_Cmd(SPI1, ENABLE);
}

//SPI 速度设置函数
//SpeedSet:
//SPI_BaudRatePrescaler_2   2分频   (SPI 36M@sys 72M)
//SPI_BaudRatePrescaler_8   8分频   (SPI 9M@sys 72M)
//SPI_BaudRatePrescaler_16  16分频  (SPI 4.5M@sys 72M)
//SPI_BaudRatePrescaler_256 256分频 (SPI 281.25K@sys 72M)
  
//void SPI2_SetSpeed(u8 SpeedSet)
//{
//	SPI2_InitStructure.SPI_BaudRatePrescaler = SpeedSet ;
//  	SPI_Init(SPI2, &SPI2_InitStructure);
//	SPI_Cmd(SPI2,ENABLE);
//} 
void SPI2_SetSpeed(u8 SpeedSet)
{
    SPI2_WaitIdle();
    SPI_Cmd(SPI2, DISABLE);
    SPI2->CR1 &= ~(0x7 << 3);
    SPI2->CR1 |= (SpeedSet & 0x7) << 3;
    SPI_Cmd(SPI2, ENABLE);
}
//SPI速度设置函数
//SPI速度=fAPB1/分频系数
//@ref SPI_BaudRate_Prescaler:SPI_BAUDRATEPRESCALER_2~SPI_BAUDRATEPRESCALER_2 256
//fAPB1时钟一般为42Mhz：
void SPI1_SetSpeed(u8 SpeedSet)
{
    SPI_Cmd(SPI1, DISABLE);
    SPI1->CR1 &= ~(0x7 << 3);
    SPI1->CR1 |= (SpeedSet & 0x7) << 3;
    SPI_Cmd(SPI1, ENABLE);
}
//SPIx 读写一个字节
//TxData:要写入的字节
//返回值:读取到的字节
u8 SPI2_ReadWriteByte(u8 TxData)
{
    if (spi_wait_flag(SPI2, SPI_I2S_FLAG_TXE) == 0)
        return 0;

    SPI_I2S_SendData(SPI2, TxData);
    if (spi_wait_flag(SPI2, SPI_I2S_FLAG_RXNE) == 0)
        return 0;

    return (u8)SPI_I2S_ReceiveData(SPI2);
}

void SPI2_WaitIdle(void)
{
    u32 timeout;

    timeout = SPI_WAIT_TIMEOUT;
    while (SPI_I2S_GetFlagStatus(SPI2, SPI_I2S_FLAG_BSY) != RESET)
    {
        if (timeout == 0)
            break;
        timeout--;
    }
}

u8 SPI1_ReadWriteByte(u8 TxData)
{
    if (spi_wait_flag(SPI1, SPI_I2S_FLAG_TXE) == 0)
        return 0;

    SPI_I2S_SendData(SPI1, TxData);
    if (spi_wait_flag(SPI1, SPI_I2S_FLAG_RXNE) == 0)
        return 0;

    return (u8)SPI_I2S_ReceiveData(SPI1);
}
