/********************************************************************************
 Extracting Longitude,Lattitude,No. of satellite locked from NEMA sentences, 
 recived from GPS receiver.

 Note: This code is applicable to any GPS receiver module wirking on 9600Bps.
 
 Products used:
 1. ATMEGA640 Developement Board (Product ID: NR-ATMEGA640-DEV-BRD)
 2. GPS Receiver MT3318 Receiver module (Product ID: NR-GPS- MT3318-Mod)
 4. Adaptor board (Product ID: ------) 
 
 Written by: Vinod Desai, NEX Robotics Pvt. Ltd.
 Edited by: Sachitanand Malewar, NEX Robotics Pvt. Ltd.
 AVR Studio Version 4.17, Build 666

 Date: 12th Sept 2011
 
 In this experiment data from the MT3318 GPS reciver is acquired, extraxted and 
 displayed on the LCD

 Concepts covered:  GPS data reception, LCD interfacing

 LCD Connections:
 			  LCD	  Microcontroller Pins
 			  RS  --> PC0
			  RW  --> PC1
			  EN  --> PC2
			  DB7 --> PC7
			  DB6 --> PC6
			  DB5 --> PC5
			  DB4 --> PC4
 
 
 GPS connections:
 			  uC RXD3 --> GPS TXD
			  uC TXD3 --> GPS RXD
			  Uc 5V   --> GPS 5V
			  uC GND  --> GPS GND
			  
 Insert the 10 pin FRC cable on
 1. PORTC to LCD Header 

 Logic :
 In the fimware,GPGGA msg data are receiver in UART3 receive ISR and stored in buffer,
 Then various data such as lattituted, longitude, number of satellite locked, Fix quality
 mode are extracted and dispalyed on LCD.
  

 LCD Display interpretation:
 ******************
 *XXXX.XXXXN SATXX*
 *XXXXX.XXXXE FIXX*
 ******************

 where,
 XXXX.XXXXN = latitude
 XXXXX.XXXXE = longitude
 SATXX = no. of satellite locked
 FIXX = GPS SPS Mode

 Note: 
 
 1. Make sure that in the configuration options following settings are 
 	done for proper operation of the code

 	Microcontroller: atmega640
 	Frequency: 14745600
 	Optimization: -Os

 2. Make sure that you copy the lcd.c file in your folder

 3. Refer to the application note MT3318 GPS Module, Datasheet MT3318.pdf and 
    Fire Bird V hardware and software manual along with this code

*********************************************************************************/

/********************************************************************************

   Copyright (c) 2010, NEX Robotics Pvt. Ltd.                       -*- c -*-
   All rights reserved.

   Redistribution and use in source and binary forms, with or without
   modification, are permitted provided that the following conditions are met:

   * Redistributions of source code must retain the above copyright
     notice, this list of conditions and the following disclaimer.

   * Redistributions in binary form must reproduce the above copyright
     notice, this list of conditions and the following disclaimer in
     the documentation and/or other materials provided with the
     distribution.

   * Neither the name of the copyright holders nor the names of
     contributors may be used to endorse or promote products derived
     from this software without specific prior written permission.

   * Source code can be used for academic purpose. 
	 For commercial use permission form the author needs to be taken.

  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
  ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
  LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
  CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
  POSSIBILITY OF SUCH DAMAGE. 

  Software released under Creative Commence cc by-nc-sa licence.
  For legal information refer to: 
  http://creativecommons.org/licenses/by-nc-sa/3.0/legalcode

********************************************************************************/

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>

#include <math.h> //included to support power function
#include <string.h>
#include "lcd.c"

#define FCPU 14745600ul //defined here to make sure that program works properly

char data;                                     // to rx current character data
unsigned char rx_start,rx_start1,rx_start2,ii; // to avoid re-writing over string
unsigned char pos,ggabite;							
char rxtxintchngdbit = 0;						
char rxtxintchngdbit2 = 0;
char dispclrbit = 0;
char usatr3_count = 0; 
char rx_string[80];                         // to store current packet
char temprory[4];                           
char *msgid[] = {                                                           
                  "GGA",
				};

char rxtxintchngd[17] = "NoCommWith GPSRx";
char gpsrecv[13] = "GPS Receving";
char satnlock[15] = "Sat Not Locked";
char sat[4] = "SAT";
char fix[4] = "FIX";

char ggamsg[76];                            // to final store of the GGA received packet 

char latitude[10];							// latitude = ddmm.mmmm							
char norsou[2];								// N/S indicator = N=North or S=South
char longitude[11];							// longitude = dddmm.mmmm
char estwst[2]; 							// E/W indicator = E=East or W=West
char posfix[2];								// positon indicator 0=fix not available or invalid,
											//					 1=GPS SPS mode, fix valid
char satellitelock[3];						// satellite used 

void readlatitude(void);
void readnorsou(void);
void readlongitude(void);
void readestwst(void);
void readposfix(void);
void readsatellitelock(void);


//function to extract the longitude from the GPGGA stored array
void readlatitude(void)
{
 for(pos=0,ggabite=18;pos<9;pos++,ggabite++)
  { latitude[pos] = ggamsg[ggabite];}
 latitude[9] = '\0';
 lcd_cursor(1,1);
 lcd_string(latitude);
}

//function to extract the North or South from the GPGGA stored array
void readnorsou(void)
{
 norsou[0] = ggamsg[28];
 norsou[1] = '\0';
 lcd_cursor(1,10);
 lcd_string(norsou);
}

//function to extract the longitude from the GPGGA stored array
void readlongitude(void)
{
 for(pos=0,ggabite=30;pos<10;pos++,ggabite++)
  { longitude[pos] = ggamsg[ggabite];}
 longitude[10] = '\0';
 lcd_cursor(2,1);
 lcd_string(longitude);
}

//function to extract the East or West from the GPGGA stored array
void readestwst(void)
{
 estwst[0] = ggamsg[41];
 estwst[1] = '\0';
 lcd_cursor(2,11);
 lcd_string(estwst);
}

//function to extract the Pos fix mode from the GPGGA stored array
void readposfix(void)
{
 posfix[0] = ggamsg[43];
 posfix[1] = '\0';
 lcd_cursor(2,16);
 lcd_string(posfix);
}

//function to extract the no. of satelite locked from the GPGGA stored array
void readsatellitelock(void)
{   
 if(ggamsg[46] != ',')
  {
   satellitelock[0] = ggamsg[45];
   satellitelock[1] = ggamsg[46];
  }
 else
  {
   satellitelock[0] = 0x30;
   satellitelock[1] = ggamsg[45];
  }
 satellitelock[2] = '\0';
 lcd_cursor(1,15);
 lcd_string(satellitelock);
}


//Function To Initialize UART3
// desired baud rate:9600
// actual baud rate:9600 (error 0.0%)
// char size: 8 bit
// parity: Disabled
void uart3_init(void)
{
 UCSR3B = 0x00; //disable while setting baud rate
 UCSR3A = 0x00;
 UCSR3C = 0x06;
 UBRR3L = 0x5F; //set baud rate lo
 UBRR3H = 0x00; //set baud rate hi
 UCSR3B = 0x90;
}

//Function To Initialize UART1
// desired baud rate:9600
// actual baud rate:9600 (error 0.0%)
// char size: 8 bit
// parity: Disabled
void uart1_init(void)
{
 UCSR1B = 0x00; //disable while setting baud rate
 UCSR1A = 0x00;
 UCSR1C = 0x06;
 UBRR1L = 0x5F; //set baud rate lo
 UBRR1H = 0x00; //set baud rate hi
 UCSR1B = 0x08;
}

//TIMER4 initialize - prescale:1024
// WGM: 0) Normal, TOP=0xFFFF
// desired value: 1Hz
// actual value:  1.000Hz (0.0%)
void timer4_init(void)
{
 TCCR4B = 0x00; //stop
 TCNT4H = 0x2C; //Counter higher 8 bit value
 TCNT4L = 0xC7; //Counter lower 8 bit value
 OCR4AH = 0x00; //Output Compair Register (OCR)- Not used
 OCR4AL = 0x00; //Output Compair Register (OCR)- Not used
 OCR4BH = 0x00; //Output Compair Register (OCR)- Not used
 OCR4BL = 0x00; //Output Compair Register (OCR)- Not used
 OCR4CH = 0x00; //Output Compair Register (OCR)- Not used
 OCR4CL = 0x00; //Output Compair Register (OCR)- Not used
 ICR4H  = 0x00; //Input Capture Register (ICR)- Not used
 ICR4L  = 0x00; //Input Capture Register (ICR)- Not used
 TCCR4A = 0x00; 
 TCCR4C = 0x00;
 TCCR4B = 0x05; //start Timer
}

//Function to Initialize PORTS
void port_init()
{
 lcd_port_config();	
}

void init_devices (void)
{
 cli();        //Clears the global interrupts
 port_init(); 
 timer4_init();//Initialize Timer4 for checking communication checking
 uart3_init(); //Initialize UART3 for serial communication for GPSRx to MCU
 uart1_init(); //Initialize UART1 for serial communication for MCU to PC for debugging

 TIMSK4 = 0x01;//timer4 overflow interrupt enable
 sei();        //Enables the global interrupts
}

// call this function for checking communication error and extracted GPS data on LCD  
void rx_data_store(void)                  
{    
 if(rxtxintchngdbit2)           // is enabled in timer4, to check still communication is established or not
  { 
   if(rxtxintchngdbit)          // still communication is not established
    {
	 if(!dispclrbit)
	  { display_clear();        // clear the LCD
	    dispclrbit = 1; }
	 lcd_wr_command (0x80);
	 lcd_string(rxtxintchngd);  // display the "NoCommWith GPSRx" message, indicate some communication error
	 lcd_wr_command (0xC0);
	 lcd_string(satnlock);      // display the "Sat Not Locked" message
     rx_start2 = 0;
	}	    
   else                         // now the communication is established
    {
	 rxtxintchngdbit2 = 0;      // make low this variable to disable communication loop
	 rxtxintchngdbit = 0;       // communication is established
	 display_clear();           // clear the LCD display
	 dispclrbit = 0;             
     rx_start2 = 0;
    }	    
   }
  else if(!(strcmp(temprory,msgid[0]))) // confirm for GPGGA msg
   {
    ggamsg[22] = 0x30;                  // store 0 at 22nd location of ggamsg[] array    
    strlcpy(ggamsg,rx_string,80);       // copy the GPGGA data from Received string to extract the data
        
    if(ggamsg[22] == 0x30)              // if not overwrited the 0 at the 22nd location of ggamsg[] array             
     {
      //display_clear();
	  if(!dispclrbit) 
	   { display_clear();               // clear the display
	     dispclrbit = 1;}
	  lcd_wr_command (0x80);
	  lcd_string(gpsrecv);              // display the "GPS Receving" message
	  lcd_wr_command (0xC0);
	  lcd_string(satnlock);             // display the "Sat Not Locked" message
	  rx_start2 = 0;
     }
	else                                // overwrited the 0 at the 22nd location of ggamsg[] array after copying 
	 {
      lcd_cursor(1,12);
	  lcd_string(sat);                  // display msg at 1st row 12th location on LCD
      lcd_cursor(2,13);
	  lcd_string(fix);                  // display msg at 2nd row 13th location on LCD		
      lcd_cursor(1,11);
	  lcd_wr_char(0x20);                // display msg at 1st row 11th location on LCD
      lcd_cursor(2,12);
	  lcd_wr_char(0x20);                // display msg at 2nd row 12th location on LCD
	  readlatitude();                   // call the funcion for reading and dispalying Latitude
	  readnorsou();                     // call the funcion for reading and dispalying North or South
	  readlongitude();                  // call the funcion for reading and dispalying Longitude
	  readestwst();                     // call the funcion for reading and dispalying East or West
	  readposfix();                     // call the funcion for reading and dispalying GPS SPS mode 
	  readsatellitelock();              // call the funcion for reading and dispalying No. of satellite locked
	  rx_start2 = 0;  
	  dispclrbit = 0;
	 }
	  //rx_start2 = 0;  
   }

  rx_start2 = 0;                        // enable the next string receiving
}

//This ISR is used to for checking the RX and TX conncetion and interchange 
//after dispalying the "NoCommWith GPSRx" message at every 5 sec

ISR(TIMER4_OVF_vect)
{
 //TIMER4 has overflowed
 TCNT4H = 0x2C; //reload counter high value
 TCNT4L = 0xC7; //reload counter low value

 if(usatr3_count < 5)
  {
   rxtxintchngdbit2 = 1; 
   rxtxintchngdbit = 1;
  }
 usatr3_count = 0; 
} 

SIGNAL(SIG_USART3_RECV) 	// ISR for receive complete interrupt
{
 data = UDR3; 				// making copy of data from UDR1 in 'data' variable 

 UDR1 = data; 				// echo data back to PC
 usatr3_count++;

 if(!(rx_start2)) 
  {
   if(data == 0x24)         // ASCII value of $      // is it start of packet  
	{   
     rx_start = 1;          // enable rx_start, to receive the next data
	 ii = 0;                // initialise it to 0 for array element 
     rxtxintchngdbit = 0;   // make this high to indicate communication is established
	}		 
  }
 if(rx_start)               // is it enabled start rx'ing
  {
   rx_string[ii] = data;    // store received data in buffer array
   if(ii>2 && ii<6)         // varible to get postion in array while storing the "GPGGA"  
    {
     temprory[ii-3] = data; // store "GPGGA" in temprory array          
     if(ii==5)              // at 6th position in array, while storing data
      { 
       if(!(strcmp(temprory,msgid[0])))     // is stored data in temprory array is equal to "GPGGA"?
        {
	     ii--;                              // take array position variable to one step back position
	     rx_start = 0;                      
	     rx_start1 = 1;                     // enable this variable for receiving next data from GPGGA 
	     rx_start2 = 1;                    
	    }
       else
        { 
         rx_start = 0;
		 rx_start1 = 0;
		 rx_start2 = 0;                     // disable this varaible to receive the new GPGGA sentence 
		} 
      }
    }	   
    ii++;
  }
  
  if(rx_start1)                             // if eabled, start rx'ing the GGA packet
   {
	rx_string[ii] = data;                   // store the received data from GPGGA msg in to Rx_string buffer array
    if(data==0x0A && rx_string[ii-1]==0x0D) // is it end of the receiving packet
     { 
      ii = 0;
      rx_start1 = 0;
      rx_start2 = 1;                        // disable this varaible to receive new GPGGA sentence
     }
     ii++;                                  // incrment the array position 
   }   
}

//Main Function
int main(void)
{
 init_devices();                             // call for initialisation 	 
 lcd_init();								 // call for LCD command initialisation

 rx_start = 0;                               // initialise this variable to zero
 rx_start1 = 0;                              // initialise this variable to zero
 rx_start2 = 0;                              // initialise this variable to zero
 ii = 0;                                     // initialise this variable to zero

 while(1)
  {
   rx_data_store();                          // call for extracting the data from GPGGA data stored buffer & display the data on LCD
  }
}





