#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>

//Macro definations
#define			FIRST_BYTE			0x23		//#
#define			LAST_BYTE			0x2A		//*
#define			SERVO1				0x31		//ASCII value of 1st servo
#define			SERVO2				0x32		//ASCII value of 2nd servo
#define			SERVO3				0x33		//ASCII value of 3rd servo
#define			SERVO4				0x34		//ASCII value of 4th servo
#define			SERVO5				0x35		//ASCII value of 5th servo



//Function To Initialize UART2
// desired baud rate:9600
// actual baud rate:9600 (error 0.0%)
// char size: 8 bit
// parity: Disabled
void uart2_init(void)
{
 UCSR2B = 0x00; //disable while setting baud rate
 UCSR2A = 0x00;
 UCSR2C = 0x06;
 UBRR2L = 0x5F; //set baud rate lo
 UBRR2H = 0x00; //set baud rate hi
 UCSR2B = 0x18;
}


//ISR can be used by user for future purpose
/*SIGNAL(SIG_USART2_RECV) 		// ISR for receive complete interrupt
{
		//Don't do anything
}*/


//Transmit function
void transmit_data_uart2(unsigned char data)
{
	while (!(UCSR2A & (1<<UDRE2)));
	UDR2 = data;									//send data through UDR2
	_delay_ms(5); 
}


//Parameter passing function accepts servo number,its angle and velocity.
void parameter_passing_function(unsigned char servo_no,unsigned char angle,unsigned char velocity)
{
	transmit_data_uart2(FIRST_BYTE);				//Send # (0x23)	
	transmit_data_uart2(servo_no);					//Send servo number
	transmit_data_uart2(angle);						//Send servo angle
	transmit_data_uart2(velocity);					//Send servo velocity
	transmit_data_uart2(LAST_BYTE);					//Send * (0x2A)
	transmit_data_uart2(LAST_BYTE);					//Send * (0x2A)
	transmit_data_uart2(LAST_BYTE);					//Send * (0x2A)
	transmit_data_uart2(LAST_BYTE);					//Send * (0x2A)
}


//Servo reset function
void reset_servo(unsigned char servo_no)
{
	parameter_passing_function(servo_no,90,60);		//Reset perticular servo with angle 90 degree and velocity as 60
}

//Function To Initialize all The Devices
void init_devices()
{
 cli(); //Clears the global interrupts
 uart2_init(); //Initailize UART1 for serial communiaction
 sei();   //Enables the global interrupts
}

//Main Function
int main(void)
{
	init_devices();	
	_delay_ms(1000);
	parameter_passing_function(SERVO1,30,30);		//Pass Servo number,angle and velocity
		
	_delay_ms(700);
	parameter_passing_function(SERVO2,145,30);		//Pass Servo number,angle and velocity

	_delay_ms(800);
	parameter_passing_function(SERVO3,23,30);		//Pass Servo number,angle and velocity

	_delay_ms(900);
	parameter_passing_function(SERVO4,80,30);		//Pass Servo number,angle and velocity

	_delay_ms(1500);
	parameter_passing_function(SERVO5,58,30);		//Pass Servo number,angle and velocity
	
	_delay_ms(2000);
	parameter_passing_function(SERVO2,85,30);		//Pass Servo number,angle and velocity

	_delay_ms(400);
	parameter_passing_function(SERVO4,180,60);		//Pass Servo number,angle and velocity

	_delay_ms(900);
	parameter_passing_function(SERVO3,62,30);		//Pass Servo number,angle and velocity

	_delay_ms(2000);
	parameter_passing_function(SERVO1,168,60);		//Pass Servo number,angle and velocity

	_delay_ms(400);
	parameter_passing_function(SERVO4,5,95);		//Pass Servo number,angle and velocity

	_delay_ms(2500);
	parameter_passing_function(SERVO2,143,30);		//Pass Servo number,angle and velocity

	_delay_ms(100);
	parameter_passing_function(SERVO4,117,60);		//Pass Servo number,angle and velocity

	_delay_ms(2000);
	parameter_passing_function(SERVO3,25,30);		//Pass Servo number,angle and velocity
	
	_delay_ms(1500);
	parameter_passing_function(SERVO5,90,30);		//Pass Servo number,angle and velocity

	_delay_ms(1500);
	reset_servo(SERVO5);							//To Reset Pass Servo number 

	_delay_ms(400);
	reset_servo(SERVO3);							//To Reset Pass Servo number 			

	_delay_ms(400);
	reset_servo(SERVO4);							//To Reset Pass Servo number 

	_delay_ms(400);
	reset_servo(SERVO2);							//To Reset Pass Servo number 

	_delay_ms(400);
	reset_servo(SERVO1);							//To Reset Pass Servo number 


	while(1);		//wait here
}



