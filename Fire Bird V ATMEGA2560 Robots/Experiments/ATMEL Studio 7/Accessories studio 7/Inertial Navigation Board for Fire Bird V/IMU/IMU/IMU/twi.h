#ifndef	TWI_H
#define	TWI_H 

#define	MAX_BUFFER_SIZE		16
#define DEVICE_ADDR_ACC 	0x32		//LSM303DLHC Accelerometer Address
#define DEVICE_ADDR_MAG		0x3C		//LSM303DLHC Magnetometer Address
#define	DEVICE_ADDR_GYR		0xD2		//L3G4200D I2C Address
#define READ 				1
#define WRITE 				0

/****************Accelerometer Register Definitions*************/
#define CTRL_REG1_A 	0x20
#define CTRL_REG2_A 	0x21
#define CTRL_REG3_A 	0x22
#define CTRL_REG4_A 	0x23
#define CTRL_REG5_A 	0x24
#define CTRL_REG6_A 	0x25
#define STATUS_REG_A 	0x27
#define OUT_X_L_A 		0x28
#define OUT_X_H_A 		0x29
#define OUT_Y_L_A 		0x2A
#define OUT_Y_H_A 		0x2B
#define OUT_Z_L_A 		0x2C
#define OUT_Z_H_A 		0x2D
#define FIFO_CTRL_REG_A 0x2E
#define FIFO_SRC_REG_A 	0x2F
#define INT1_CFG_A 		0x30
#define INT1_SRC_A 		0x31
#define INT1_TSH_A 		0x32
#define INT1_DURATION_A 0x33
#define INT2_CFG_A 		0x34
#define INT2_SRC_A 		0x35
#define INT2_THS_A 		0x36
#define INT2_DURATION_A 0x37
#define CLICK_CFG_A		0x38
#define CLICK_SRC_A		0x39
#define CLICK_THS_A		0x3A
#define TIME_LIMIT_A 	0x3B
#define TIME_LATENCY_A	0x3C
#define TIME_WINDOW_A	0x3D
/***************************************************************/

/******************Magnetometer Definitions*********************/
#define CRA_REG_M		0x00
#define CRB_REG_M		0x01
#define MR_REG_M		0x02
#define OUT_X_H_M		0x03
#define OUT_X_L_M		0x04
#define OUT_Z_H_M		0x05
#define OUT_Z_L_M		0x06
#define OUT_Y_H_M		0x07
#define OUT_Y_L_M		0x08
#define SR_REG_MG		0x09
#define IRA_REG_M		0x0A
#define IRB_REG_M		0x0B
#define IRC_REG_M		0x0C
#define TEMP_OUT_H_M	0x31
#define TEMP_OUT_L_M	0x32


/******************L3G4200D Gyroscope Definitions*********************/
#define WHO_AM_I 0x0F
#define CTRL_REG1 0x20
#define CTRL_REG2 0x21
#define CTRL_REG3 0x22
#define CTRL_REG4 0x23
#define CTRL_REG5 0x24
#define OUT_TEMP 0x26
#define STATUS_REG 0x27
#define OUT_X_L 0x28
#define OUT_X_H 0x29
#define OUT_Y_L 0x2A
#define OUT_Y_H 0x2B
#define OUT_Z_L 0x2C
#define OUT_Z_H 0x2D
#define FIFO_CTRL_REG 0x2E
#define FIFO_SRC_REG 0x2F
#define INT1_CFG 0x30
#define INT1_SRC 0x31
#define INT1_TSH_XH 0x32
#define INT1_TSH_XL 0x33
#define INT1_TSH_YH 0x34
#define INT1_TSH_YL 0x35
#define INT1_TSH_ZH 0x36
#define INT1_TSH_ZL 0x37
#define INT1_DURATION 0x38



/***************************************************************/
void TWI_Init(void);
unsigned char Send_TWI_Byte(unsigned char DEVICE_ADDR,unsigned char Reg_ADDR, unsigned char Data);
unsigned char Read_TWI_Byte(unsigned char DEVICE_ADDR,unsigned char Reg_ADDR);
unsigned char Read_Multi_Byte(unsigned char DEVICE_ADDR,unsigned char Reg_ADDR);
unsigned char Send_TWI(unsigned char *Data,unsigned char Len);
unsigned char Read_TWI(unsigned char *Data,unsigned char Len);
unsigned char TWI_Status(unsigned char status_code);

#endif
