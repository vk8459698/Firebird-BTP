#include <avr/io.h>
#include <util/delay.h>
#include "twi.h"


extern unsigned char TWI_WR_Buf[MAX_BUFFER_SIZE];
extern unsigned char TWI_RD_Buf[MAX_BUFFER_SIZE];
extern unsigned char Status;
extern unsigned char TWI_Data;

//extern ISR(TWI_vect);


void TWI_Init(void)
{
 TWBR = 0x01;											//Bit rate
 TWSR = (0<<TWPS1)|(0<<TWPS0);							//Setting Prescaler Bits
 TWCR = 0x80;											//(1<<TWINT) and all bits cleared
 //SCL freq= F_CPU/(16+2(TWBR)*4^TWPS)
}

void Send_Start()
{
 TWCR = (1<<TWINT)|(1<<TWSTA)|(1<<TWEN)|(0<<TWSTO);		//Clear TWINT flag,Put start condition on SDA,Enable TWI
}


void Send_Stop()
{
 TWCR= (1<<TWINT)|(1<<TWEN)|(1<<TWSTO)|(0<<TWSTA)|(0<<TWSTO);//Clear TWINT flag, Put stop condition on SDA,Enable TWI
}


unsigned char Send_TWI(unsigned char *Data,unsigned char Len)
{
 while(Len)
 {
  TWDR = *Data;
  if(TWI_Status(0x28))
  {
   return 1;
  } 
  Len--;
  Data++;
 }
 return 0;
}


unsigned char Read_TWI(unsigned char *Data,unsigned char Len)
{
 while(Len)
 {
  if(Len == 1)											//Last Byte
  {
   TWCR = (1<<TWINT)|(1<<TWEN)|(0<<TWSTA)|(0<<TWSTO);	//Set hardware to send NACK
   if(TWI_Status(0x58))									//last byte has been received and NACK has been returned
   {
    return 1;
   }		
   *Data = TWDR;										
  }
  else
  {
   TWCR = (1<<TWINT)|(1<<TWEN)|(0<<TWSTA)|(0<<TWSTO)|(1<<TWEA);	//Set hardware to send ACK
   if(TWI_Status(0x50))									//last byte has been received and ACK has been returned
   {
    return 1;
   }		
   *Data = TWDR;
  }
  Data++;
  Len--;
 }
 return 0;
}


unsigned char TWI_Status(unsigned char status_code)
{
 while(!(TWCR & (1<<TWINT))); 						// Wait till start condition is transmitted
 while((TWSR & 0xF8)!= status_code); 							// Check for the acknowledgement
 Status = TWSR;
 if(Status != status_code)
 {
  return 1;
 }
 else
 {
  return 0;
 }
}


unsigned char Read_Multi_Byte(unsigned char DEVICE_ADDR,unsigned char Reg_ADDR)
{
 Send_Start();
 if(TWI_Status(0x08))									//Start has been Transmitted
 {
  return 1;
 }

 TWDR = DEVICE_ADDR | WRITE;							// Send Address
 TWCR = (1<<TWINT)|(1<<TWEN)|(0<<TWSTA)|(0<<TWSTO);		//For contineus Data Transfer
 if(TWI_Status(0x18))									//Device address and Write has been transmitted
 {
  return 1;
 }

 TWDR = Reg_ADDR;										
 TWCR = (1<<TWINT)|(1<<TWEN)|(0<<TWSTA)|(0<<TWSTO);		//For contineus Data Transfer
 if(TWI_Status(0x28))									//Reg Adress has been Transmitted
 {
  return 1;
 }
 
 Send_Start();											//Repeate Start
 if(TWI_Status(0x10))									//Repeate Start has been transmitted
 {
  return 1;
 }

 TWDR = DEVICE_ADDR | READ;								//Device Address , read has been Transmitted
 TWCR = (1<<TWINT)|(1<<TWEN)|(0<<TWSTA)|(0<<TWSTO);		//For contineus Data Trabsfer
 if(TWI_Status(0x40))
 {
  return 1;
 }
 if(Read_TWI(TWI_RD_Buf,7))
 {
  Send_Stop();
  return 1;
 }
 Send_Stop();
 return 0;
}


unsigned char Send_TWI_Byte(unsigned char DEVICE_ADDR,unsigned char Reg_ADDR, unsigned char Data)
{
 Send_Start();
 if(TWI_Status(0x08))									//Start has been Transmitted
 {
  return 1;
 }

 TWDR = DEVICE_ADDR | WRITE;							// Send Address
 TWCR = (1<<TWINT)|(1<<TWEN)|(0<<TWSTA)|(0<<TWSTO);		//For contineus Data Trabsfer
 if(TWI_Status(0x18))									//Device address and Write has been transmitted
 {
  return 1;
 }

 TWDR = Reg_ADDR;										
 TWCR = (1<<TWINT)|(1<<TWEN)|(0<<TWSTA)|(0<<TWSTO);		//For contineus Data Trabsfer
 if(TWI_Status(0x28))									//Reg Adress has been Transmitted
 {
  return 1;
 }

 TWDR = Data;											
 TWCR = (1<<TWINT)|(1<<TWEN)|(0<<TWSTA)|(0<<TWSTO);		//For contineus Data Trabsfer
 if(TWI_Status(0x28))									//Data has been Transmitted
 {
  Send_Stop();
  return 1;
 }
 else
 {
  Send_Stop();
  return 0;
 }
}


unsigned char Read_TWI_Byte(unsigned char DEVICE_ADDR,unsigned char Reg_ADDR)
{
 Send_Start();
 if(TWI_Status(0x08))									//Start has been Transmitted
 {
  return 1;
 }
 
 TWDR = DEVICE_ADDR | WRITE;							// Send Address
 TWCR = (1<<TWINT)|(1<<TWEN)|(0<<TWSTA)|(0<<TWSTO);		//For contineus Data Transfer
 if(TWI_Status(0x18))									//Device address and Write has been transmitted
 {
  return 1;
 }
 
 TWDR = Reg_ADDR;										
 TWCR = (1<<TWINT)|(1<<TWEN)|(0<<TWSTA)|(0<<TWSTO);		//For contineus Data Transfer
 if(TWI_Status(0x28))									//Reg Adress has been Transmitted
 {
  return 1;
 }

 Send_Start();
 if(TWI_Status(0x10))									//Repeat Start has been Transmitted
 {
  return 1;
 }

 TWDR = DEVICE_ADDR | READ;								//Device Address , read has been Transmitted
 TWCR = (1<<TWINT)|(1<<TWEN)|(0<<TWSTA)|(0<<TWSTO);		//For contineus Data Transfer
 if(TWI_Status(0x40))
 {
  return 1;
 }
 
 TWCR = (1<<TWINT)|(1<<TWEN)|(0<<TWSTA)|(0<<TWSTO);		//Set hardware to send NACK
 if(TWI_Status(0x58))									//Last Byte has been received and NACK has been returned
 {
  Send_Stop();
  return 1;
 }
 TWI_Data = TWDR;
 Send_Stop();
 return 0;
}
