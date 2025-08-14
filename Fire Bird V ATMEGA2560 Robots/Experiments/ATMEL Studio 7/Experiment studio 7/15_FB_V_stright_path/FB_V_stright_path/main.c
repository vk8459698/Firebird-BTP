/********************************************************************************
 Written by: NEX Robotics Pvt. Ltd.
 AVR Studio Version 7.0

 Date: 6th March 2016

 This experiment demonstrates use of position encoders to achieve exactly straight path.
 Concepts covered: External Interrupts, Position control,Timer
 Microcontroller pins used:
 PORTA3 to PORTA0: Robot direction control
 PL3, PL4: Robot velocity control. 
 PE4 (INT4): External interrupt for left motor position encoder 
 PE5 (INT5): External interrupt for the right position encoder

 Note: 
 
 1. reference_count decide the actual velocity of robot.
	reference count should be in between 0 to 8, 0 for minimum velocity 8 for maximum velocity (It should be lower to achieve exact straight path)
	
 2. Make sure that in the configuration options following settings are 
 	done for proper operation of the code

 	Microcontroller: atmega2560
    Frequency: 14745600
 	Optimization: -O0  (For more information read section: Selecting proper optimization 
 					options below figure 2.22 in the Software Manual)

 3.	It is observed that external interrupts does not work with the optimization level -Os

 4. Auxiliary power can supply current up to 1 Ampere while Battery can supply current up to 
 	2 Ampere. When both motors of the robot changes direction suddenly without stopping, 
	it produces large current surge. When robot is powered by Auxiliary power which can supply
	only 1 Ampere of current, sudden direction change in both the motors will cause current 
	surge which can reset the microcontroller because of sudden fall in voltage. 
	It is a good practice to stop the motors for at least 0.5seconds before changing 
	the direction. This will also increase the useable time of the fully charged battery.
	the life of the motor.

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
#include "lcd.h"
   
#define wheelDiameter      51.8            // Wheel diameter of FBV robot
#define encoderResolution  30              // Encoder count of FBV robot per 360 degree wheel rotation
#define twoWheelDistance   150.0           // Distance between two wheels of FBV robot
#define encoder_count_difference  4        // Error calibration value

#define Left_motor_startup_velocity   95   //Set startup velocity of left motor
#define Right_motor_startup_velocity  95   //set startup velocity of right motor
#define Left_motor_velocity_min   0        //set left minimum velocity for left motor
#define Right_motor_velocity_min  0        //set left minimum velocity for right motor
#define reference_count 3                  //reference count should be in between 0 to 8, 0 for minimum velocity 8 for maximum velocity (It should be lower to achieve exact straight path)
								

//*******************************************Variables*****************************************************
float wheelCircumference;         
float angularResolution;
float wheelRotation_360;
float circleCircumference;
float linearResolution;

long int ShaftCountLeft = 0;                //to keep track of left position encoder 
long int ShaftCountLeftPrev = 0;            //to keep track of previous value of left position encoder
long int ShaftCountRight = 0;               //to keep track of right position encoder
long int ShaftCountRightPrev = 0;           //to keep track of previous value of right position encoder                       
long int ERROR=0,ERROR1=0;
unsigned char volatile FB_Flag=0;
//***********************************************************************************************************
//Function to configure ports to enable robot's motion
void motion_pin_config (void) 
{
	 DDRA = DDRA | 0x0F;                    //Setting PA0 to PA3 pins as output for direction control 
	 PORTA = PORTA & 0xF0;                  //Setting PA0 to PA3 pins at Pull down
	 DDRL = DDRL | 0x18;                    //Setting PL3 and PL4 pins as output for PWM generation
	 PORTL = PORTL | 0x18;                  //PL3 and PL4 pins are for velocity control using PWM.
}

//Function to configure INT4 (PORTE 4) pin as input for the left position encoder
void left_encoder_pin_config (void)
{
	 DDRE  = DDRE & 0xEF;                    //Set the direction of the PORTE 4 pin as input
	 PORTE = PORTE | 0x10;                   //Enable internal pull-up for PORTE 4 pin
}

//Function to configure INT5 (PORTE 5) pin as input for the right position encoder
void right_encoder_pin_config (void)
{
	 DDRE  = DDRE & 0xDF;                   //Set the direction of the PORTE 4 pin as input
	 PORTE = PORTE | 0x20;                  //Enable internal pull-up for PORTE 4 pin
}

//Function to initialize ports
void port_init()
{
	 motion_pin_config();                  //robot motion pins initialization
	 left_encoder_pin_config();            //left encoder pin initialization
	 right_encoder_pin_config();           //right encoder pin initialization	
}

void left_position_encoder_interrupt_init (void) //Interrupt 4 enable
{
	 cli();                                //Clears the global interrupt
	 EICRB = EICRB | 0x02;                 //INT4 is set to trigger with falling edge
	 EIMSK = EIMSK | 0x10;                 //Enable Interrupt INT4 for left position encoder
	 sei();                                // Enables the global interrupt 
}

void right_position_encoder_interrupt_init (void) //Interrupt 5 enable
{
	 cli();                                //Clears the global interrupt
	 EICRB = EICRB | 0x08;                 //INT5 is set to trigger with falling edge
	 EIMSK = EIMSK | 0x20;                 //Enable Interrupt INT5 for right position encoder
	 sei();                                // Enables the global interrupt 
}
//ISR for right position encoder
ISR(INT5_vect)  
{
	if(FB_Flag ==1)
	ShaftCountRight++;                  //increment right shaft position count in forward direction
	else
	ShaftCountRight--;                  //decrement right shaft position count in reverse direction
}

//ISR for left position encoder
ISR(INT4_vect)
{
	if(FB_Flag==1)
	ShaftCountLeft++;                   ///increment left shaft position count in forward direction
	else
	ShaftCountLeft--;                   //decrement left shaft position count in reverse direction
}

// Timer 5 initialized in PWM mode for velocity control
// Prescale:64
// PWM 8bit fast, TOP=0x00FF
// Timer Frequency:900.000Hz
void timer5_init()
{
	TCCR5B = 0x00;	                  //Stop
	TCNT5H = 0xFF;	                  //Counter higher 8-bit value to which OCR5xH value is compared with
	TCNT5L = 0x01;	                 //Counter lower 8-bit value to which OCR5xH value is compared with
	OCR5AH = 0x00;	                 //Output compare register high value for Left Motor
	OCR5AL = 0xFF;	                 //Output compare register low value for Left Motor
	OCR5BH = 0x00;	                 //Output compare register high value for Right Motor
	OCR5BL = 0xFF;	                 //Output compare register low value for Right Motor
	OCR5CH = 0x00;	                 //Output compare register high value for Motor C1
	OCR5CL = 0xFF;	                 //Output compare register low value for Motor C1
	TCCR5A = 0xA9;	                 /*{COM5A1=1, COM5A0=0; COM5B1=1, COM5B0=0; COM5C1=1 COM5C0=0}
 					                 For Overriding normal port functionality to OCRnA outputs.
				  	                {WGM51=0, WGM50=1} Along With WGM52 in TCCR5B for Selecting FAST PWM 8-bit Mode*/
	TCCR5B = 0x0B;	                //WGM12=1; CS12=0, CS11=1, CS10=1 (Prescaler=64)
}

//TIMER1 initialize - prescale:64
// WGM: 0) Normal, TOP=0xFFFF
// desired value: 250mSec
// actual value: 249.996mSec (0.0%)
void timer1_init()
{
	TCCR1B = 0x00;	                 //Stop
	TCNT1H = 0x1F;                  //Counter higher 8-bit value to which OCR5xH value is compared with
	TCNT1L = 0x01;	                //Counter lower 8-bit value to which OCR5xH value is compared with
	OCR1AH = 0xE0;                  //Output compare register high value for Left Motor
	OCR1AL = 0xFF;	                //Output compare register low value for Left Motor
	OCR1BH = 0xE0;                  //Output compare register high value for Right Motor
	OCR1BL = 0xFF;	                //Output compare register low value for Right Motor
	OCR1CH = 0x00;	                //Output compare register high value for Motor C1
	OCR1CL = 0x00;	                //Output compare register low value for Motor C1
	ICR1H  = 0xE0;
	ICR1L  = 0xFF;
	TCCR1A = 0x00;	               /*{COM5A1=1, COM5A0=0; COM5B1=1, COM5B0=0; COM5C1=1 COM5C0=0}
 					                For Overriding normal port functionality to OCRnA outputs.
				  	               {WGM51=0, WGM50=1} Along With WGM52 in TCCR5B for Selecting FAST PWM 8-bit Mode*/
	TCCR1B = 0x03;          	   //WGM12=1; CS12=0, CS11=1, CS10=1 (Prescaler=64)
}

// Function for robot velocity control
void velocity (unsigned char left_motor, unsigned char right_motor)
{
	OCR5AL = (unsigned char)left_motor;
	OCR5BL = (unsigned char)right_motor;
}

//Function used for setting motor's direction
void motion_set (unsigned char Direction)
{
	 unsigned char PortARestore = 0;
	 Direction &= 0x0F; 		// removing upper nibble for the protection
	 PortARestore = PORTA; 		// reading the PORTA original status
	 PortARestore &= 0xF0; 		// making lower direction nibble to 0
	 PortARestore |= Direction; // adding lower nibble for forward command and restoring the PORTA status
	 PORTA = PortARestore; 		// executing the command
}

void forward (void)               //both wheels forward
{
	FB_Flag=1;
	motion_set(0x06);
}

void back (void)                //both wheels backward
{
	FB_Flag=0;
	 motion_set(0x09);
}

void left (void)               //Left wheel backward, Right wheel forward
{
	 motion_set(0x05);
}

void right (void)              //Left wheel forward, Right wheel backward
{
	motion_set(0x0A);
}
void soft_left (void)          //Left wheel stationary, Right wheel forward
{
	motion_set(0x04);
}

void soft_right (void)         //Left wheel forward, Right wheel is stationary
{
	motion_set(0x02);
}

void stop (void)
{
	motion_set(0x00);          // both wheel stop
}


// Timer overflow ISR**************
ISR(TIMER1_OVF_vect)
{
	long int loopCountLeft = 0, loopCountRight = 0;   
	int Kp = 3; 
	long int temp_OCR5AL;
	long int temp_OCR5BL;
	TCNT1H = 0x1F;                                     
	TCNT1L = 0x01;                                    //reload counter
	
	if(FB_Flag ==1)                                  //Check whether motor moves in forward direction        
	{
		loopCountLeft = ShaftCountLeft-ShaftCountLeftPrev;            // Check the error of encoder count within 250 ms
		loopCountRight = ShaftCountRight-ShaftCountRightPrev;         // Check the error of encoder count within 250 ms
	}
	else if(FB_Flag == 0)                           //Check whether motor moves in backward direction
	{
		loopCountLeft = ShaftCountLeftPrev-ShaftCountLeft;          // Check the error of encoder count within 250 ms
		loopCountRight = ShaftCountRightPrev-ShaftCountRight;       // Check the error of encoder count within 250 ms
	}
	
	ERROR = loopCountLeft-reference_count;                         // Check the difference between reference count and present count 
	ERROR= ERROR*Kp;                                               // multiply difference count error with  proportional constant
	temp_OCR5AL = (long int)((long int)OCR5AL-ERROR);              // calculate the OCR (PWM) value according to error calculation and put it in OCR resistor
	OCR5AL=(unsigned char)temp_OCR5AL;
	
	ERROR1 = loopCountRight-reference_count;                      //Check the difference between reference count and present count 
	ERROR1= ERROR1*Kp;                                            // multiply difference count error with  proportional constant
	temp_OCR5BL = (long int)((long int)OCR5BL-ERROR1);            // calculate the OCR (PWM) value according to error calculation and put it in OCR resistor
	OCR5BL=(unsigned char)temp_OCR5BL;
	
	ShaftCountLeftPrev = ShaftCountLeft;                         //Update the previous encoder count with present encoder count
	ShaftCountRightPrev = ShaftCountRight;                       //Update the previous encoder count with present encoder count

}
//Function to initialize all the devices
void init_devices()
{
	 cli();                                                  //Clears the global interrupt
	 lcd_init();                                             //Initializes LCD
	 port_init();                                            //Initializes all the ports
	 timer5_init();                                          //Initializes timer5 for pwm generation
	 timer1_init();                                          //Initializes timer1 for 250msec generation
	 left_position_encoder_interrupt_init();                 //Initializes interrupt pin for left encoder
	 right_position_encoder_interrupt_init();                //Initializes interrupt pin for right encoder
	 TIMSK1=0x01;                                            //start timer1
	 sei();                                                  //Enables the global interrupt 
}

//Main Function
int main(void)
{
	init_devices();
	lcd_cursor(1,3);
	lcd_string("Nex Robotics");
	wheelCircumference = wheelDiameter*3.1416;                                     // wheel circumference calculation
	linearResolution = (float)(wheelCircumference/(float)encoderResolution);       // linear resolution calculation using encoder resolution
	circleCircumference= twoWheelDistance*3.1416;                                  // circle circumference calculation traced by robot
	wheelRotation_360 = circleCircumference/wheelCircumference;                    //Wheel rotation count for 360 degree rotation of robot
	angularResolution = (float)((float)360/((float)encoderResolution*wheelRotation_360));    //angular resolution calculation 
	velocity(Left_motor_startup_velocity,Right_motor_startup_velocity);                    //Set the startup velocity of robot
	forward();                                                                     // Function to move the robot in forward direction
	while(1)
	{
	}
}
