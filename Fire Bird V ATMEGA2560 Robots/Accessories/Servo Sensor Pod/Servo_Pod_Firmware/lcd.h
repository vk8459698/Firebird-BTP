
// ---------------------------------	Macro definations	----------------------------------
#define sbit(reg,bit)		reg |= (1<<bit)						// Macro defined for Setting a bit of any register.
#define cbit(reg,bit)		reg &= ~(1<<bit)					// Macro defined for Clearing a bit of any register.
#define lcd_port 			PORTC
#define RS 0
#define RW 1
#define EN 2

#define DATA_PORT()			sbit(lcd_port,RS)
#define	COMMAND_PORT()		cbit(lcd_port,RS)
#define READ_DATA()			sbit(lcd_port,RW)
#define WRITE_DATA()		cbit(lcd_port,RW)
#define EN_HI()				sbit(lcd_port,EN)
#define EN_LW()				cbit(lcd_port,EN)

void lcd_port_config (void);
void port_init();
void init_devices (void);
unsigned char Busy_wait();
void lcd_wr_command(unsigned char data);
void lcd_wr_char(unsigned char data);
void lcd_init();
void lcd_cursor (char row, char column);
void lcd_string(char *str);
void lcd_home();
void lcd_clear();
unsigned long int getPow(unsigned char value, unsigned char multiplier);
char getDigits(const unsigned long int number, unsigned char digit);
void lcd_print (char row, char coloumn, unsigned long int value, int digits);
