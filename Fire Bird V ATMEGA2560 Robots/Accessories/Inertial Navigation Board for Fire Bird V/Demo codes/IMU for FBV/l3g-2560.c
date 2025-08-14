//Working for FBV
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <math.h>
#include  <stdlib.h>
#include "twi.h"
#include "lcd.c"



/********************Common Definitions***************************************/
#define MAX_BUFFER_SIZE		16


/***********************Global Variables***************************************/
unsigned char TWI_WR_Buf[MAX_BUFFER_SIZE];
unsigned char TWI_RD_Buf[MAX_BUFFER_SIZE];
unsigned char Status=0;
unsigned char TWI_Data=0;
signed short int data_out;
signed char	a;
signed short int X_Acc,Y_Acc,Z_Acc=0;
signed short int X_Mag,Y_Mag,Z_Mag=0;
signed short int X_Data,Y_Data,Z_Data=0;
signed short int X_Disp,Y_Disp,Z_Disp=0;
signed short int X_Zero_Rate,Y_Zero_Rate,Z_Zero_Rate=0;
float Displacement;
/*****************************************************************************/


//USART Baud rate = 115.2K bps

void UART0_Init(void)
{
 UCSR2B = 0x00; 								//disable while setting baud rate
 UCSR2A = 0x00;
 UCSR2C = 0x06;
 UBRR2L = 0x5F; 								//set baud rate lo   07
 UBRR2H = 0x00; 								//set baud rate hi
 UCSR2B = 0x08;									//Transmit Enable
}



//Function to configure eight switches
void switchs_config (void)
{
 DDRE = DDRE & 0x7F;   							//PORTE pin set as input  
 PORTE = PORTE | 0x80; 							//PORTE internal pull-up enabled
}


//Function to configure LCD port
void lcd_port_config (void)
{
 DDRC = DDRC | 0xF7;      						//all the LCD pin's direction set as output
 PORTC = PORTC & 0x80;    						// all the LCD pins are set to logic 0 except PORTC 7
}


void InitializeBoard(void)
{
 UART0_Init();
 switchs_config();
 TWI_Init();
 lcd_port_config();
 _delay_ms(10);
}


void SetZeroRate(void)
{
 unsigned int i=0;
 for(i=0;i<100;i++)
 {
  if(Read_Multi_Byte(DEVICE_ADDR_GYR,0x80 | STATUS_REG))
  {

  }
  else
  {  
   X_Data = TWI_RD_Buf[1];
   X_Data|= (signed short int)TWI_RD_Buf[2] << 8;
   X_Zero_Rate+= X_Data; 
      
   Y_Data = TWI_RD_Buf[3];
   Y_Data|= (signed short int)TWI_RD_Buf[4] << 8;
   Y_Zero_Rate+= Y_Data; 
   
   Z_Data = TWI_RD_Buf[5];
   Z_Data|= (signed short int)TWI_RD_Buf[6] << 8;
   Z_Zero_Rate+= Z_Data & 0xFFF; 
  }
 }
 X_Zero_Rate = X_Zero_Rate/100;
 Y_Zero_Rate = Y_Zero_Rate/100;
 Z_Zero_Rate = Z_Zero_Rate/100;
 
}

/*
	This function get Gyroscope XYZ parameters through TWI bus

*/
unsigned char GetXYZRate(void)
{
  unsigned char Temp=0;
  if(Read_Multi_Byte(DEVICE_ADDR_GYR,0x80 | STATUS_REG))
  {
   while(1);
  }
  else
  {  
   if((TWI_RD_Buf[0] & 0x08)==0x08)
   {
    X_Data = TWI_RD_Buf[1];
    X_Data|= (signed short int)TWI_RD_Buf[2] << 8;
           
    Y_Data = TWI_RD_Buf[3];
    Y_Data|= (signed short int)TWI_RD_Buf[4] << 8;
	    
    Z_Data = TWI_RD_Buf[5];
    Z_Data|= (signed short int)TWI_RD_Buf[6] << 8;
     
	TWI_RD_Buf[0] = 0x00;

	Temp = 1;
   }
   else
   {
    Temp = 0;
   }
  }
  return (Temp);
} 


/*
	This function get Accelerometer XYZ parameters through TWI bus
*/

unsigned char GetXYZAcc(void)
{
 unsigned char Temp = 0;
 if(Read_Multi_Byte(DEVICE_ADDR_ACC,0x80 | STATUS_REG_A))
 {
  while(1);
 }
 else
 {
  if((TWI_RD_Buf[0] & 0x08)==0x08)
   {
    X_Acc = TWI_RD_Buf[1];
    X_Acc|= (signed short int)TWI_RD_Buf[2] << 8;
          
    Y_Acc = TWI_RD_Buf[3];
    Y_Acc|= (signed short int)TWI_RD_Buf[4] << 8;
        
    Z_Acc = TWI_RD_Buf[5];
    Z_Acc|= (signed short int)TWI_RD_Buf[6] << 8;
     
	TWI_RD_Buf[0] = 0x00;
	Temp = 1;
   }
   else
   {
    Temp = 0;
   }
  }
   return (Temp);
}

/*
	This function get Magnetometer XYZ parameters through TWI bus
*/	

unsigned char GetXYZMag(void)
{
  unsigned char Temp=0;

  if(Read_TWI_Byte(DEVICE_ADDR_MAG,SR_REG_MG))  	//Check if new data is available
  {
   while(1);
  }
  else
  {
   if((TWI_Data & 0x01)==0x01)	  					//IF new data is available
   {
    if(Read_Multi_Byte(DEVICE_ADDR_MAG,MR_REG_M))   //Read new data
    {
     while(1);										//if read fails loop here
    }
    else			 							    //Buffer new data
    {  
     X_Mag = TWI_RD_Buf[2];
     X_Mag|= (signed short int)TWI_RD_Buf[1] << 8;
      
     Y_Mag = TWI_RD_Buf[4];
     Y_Mag|= (signed short int)TWI_RD_Buf[3] << 8;
      
     Z_Mag = TWI_RD_Buf[6];
     Z_Mag|= (signed short int)TWI_RD_Buf[5] << 8;
      
	 Temp = 1;
    }
   }
   else
   {
    Temp = 0;
   }
  }
  return (Temp);
}


int main()
{
 unsigned char switch_status,status_flag;
 InitializeBoard();
 lcd_set_4bit();                						 	// set the LCD in 4 bit mode
 lcd_init();      	
 lcd_string(1, 1, " LSM303DLHC AND ");               		// initialize the LCD with its commands
 lcd_string(2, 1, " L3G4200D MODULE");
 _delay_ms(2000);
 lcd_wr_command(0x01);

 if(Read_TWI_Byte(DEVICE_ADDR_GYR,WHO_AM_I)) 				//WHO AM I
 {
  while(1);
 }
 Send_TWI_Byte(DEVICE_ADDR_GYR,CTRL_REG1,0x0F);				//ODR=100Hz, BW = 12.5,Normal Mode, XYZ enable	
 Send_TWI_Byte(DEVICE_ADDR_GYR,CTRL_REG4,0x90);				//BDU update, 500DPS
 
 Send_TWI_Byte(DEVICE_ADDR_ACC,CTRL_REG1_A,0x97);			//Normal Mode, 1344HZ, XYZ enabled
 Send_TWI_Byte(DEVICE_ADDR_ACC,CTRL_REG4_A,0xA0);			//BDU update, Full scale selection +-8G

 Send_TWI_Byte(DEVICE_ADDR_MAG,CRA_REG_M,0x10);	  			//15Hz Output Rate, Temp Disabled
 Send_TWI_Byte(DEVICE_ADDR_MAG,CRB_REG_M,0x20);				//+-1.3 Guass,
 Send_TWI_Byte(DEVICE_ADDR_MAG,MR_REG_M,0x00);				//Continuous Conversion Mode


 while(1)
 {
  /**********************Gyroscope X,Y,Z*****************************/          			 
  /*																*/
  /******************************************************************/
  if(GetXYZRate())
  {
  //X axis
   lcd_string(1, 1, "G");
   lcd_string(1, 3, "X");
   lcd_print(1, 4, abs(X_Data), 3);
   
   //Y axis
   lcd_string(1, 8, "Y");
   lcd_print(1, 9, abs(Y_Data), 3);
   
   
   //Z axis
   lcd_string(1, 13, "Z");
   lcd_print(1, 14, abs(Z_Data), 3);   
  }

  /**********************Accelerometer*******************************/
  /*          Accelerometer X,Y,Z sensitivity@ +-8g = 4mg/LSB		*/
  /*		  i.e. 1g = 250LSB or 1/0.004LSB						*/
  /*																*/
  /******************************************************************/
  if(GetXYZAcc())
  {
  //X axis
   
   //Displacement = ((float)X_Acc * 0.004 * 10.0)/16.0;
   //X_Acc = (signed short int)Displacement;
   
   //Y axis
   
   //Displacement = ((float)Y_Acc * 0.004 * 10.0)/16.0;
   //Y_Acc = (signed short int)Displacement;
   
   //Z axis
   
   //Displacement = ((float)Z_Acc * 0.004 * 10.0)/16.0;
   //Z_Acc = (signed short int)Displacement;
  }

  /*********************************************************************/


/*********************   Magnetometer   ***************************/
  /*																*/
  /*	X Sensitivity @ +-1.3guass = 1100LSb/Gauss  				*/
  /*	Y Sensitivity @ +-1.3guass = 1100LSb/Gauss					*/
  /*	Z Sensitivity @ +-1.3guass = 980LSb/Gauss					*/
  /*																*/
  /******************************************************************/
  if(GetXYZMag())
  {
   //X axis
   
   //Displacement = ((float)X_Mag / 1100.0) * 100.0;
   //X_Mag = (signed short int)Displacement;
   
   //Y axis
   
   //Displacement = ((float)Y_Mag / 1100.0) * 100.0;
   //Y_Mag = (signed short int)Displacement;

   //Z axis
   
   //Displacement = ((float)Z_Mag / 980.0) * 100.0;
   //Z_Mag = (signed short int)Displacement;
  }
  /*********************************************************************/

  switch_status = PINE;
  if((switch_status & 0x80) == 0x00)
  {
	status_flag = 1;
  }
  if(((switch_status & 0x80) == 0x00) && (status_flag == 1))
  {
   /******* Output of Magnetometer *******/
//X Axis
   lcd_string(2, 1, "M");
   if((X_Mag & 0x8000)==0x8000)	
   {
    lcd_string(2, 3, "-");
   }
   else							
   {
    lcd_string(2, 3, "+");
   }
   lcd_print(2, 4, abs(X_Mag), 3);

//Y Axis
   if((Y_Mag & 0x8000)==0x8000)	
   {
    lcd_string(2, 8, "-");
   }
   else							
   {
    lcd_string(2, 8, "+");
   }
   lcd_print(2, 9, abs(Y_Mag), 3);

//Z Axis
   if((Z_Mag & 0x8000)==0x8000)	
   {
    lcd_string(2, 13, "-");
   }
   else							
   {
    lcd_string(2, 13, "+");
   }
   lcd_print(2, 14, abs(Z_Mag), 3);
   status_flag = 0;
  }

  else
  {
/******* Output of Accelerometer *******/
//X Axis
   status_flag = 0;
   lcd_string(2, 1, "A");
   if((X_Acc & 0x8000)==0x8000) 
   {
    lcd_string(2, 3, "X-");	
   }
   else						    
   {
    lcd_string(2, 3, "X+");	
   }
   lcd_print(2, 5, abs(X_Acc), 2);

//Y Axis
   if((Y_Acc & 0x8000)==0x8000) 
   {	
	lcd_string(2, 8, "Y-");
   }
   else						    
   {
    lcd_string(2, 8, "Y+");
   }
   lcd_print(2, 10, abs(Y_Acc), 2);

//Z Axis
   if((Z_Acc & 0x8000)==0x8000) 
   {	
	lcd_string(2, 13, "Z-");
   }
   else						    
   {
    lcd_string(2, 13, "Z+");
   }
   lcd_print(2, 15, abs(Z_Acc), 2);
  }
  //_delay_ms(10);										//For faster data on serial,comment this delay
 }
}
