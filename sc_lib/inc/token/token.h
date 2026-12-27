#ifndef _TOKEN_H_
#define _TOKEN_H_





typedef  void (*iapfun)(void); 			// Define a function-pointer type

typedef struct
{

	char authorization[128];			// Signature used during the check
	
	char version[8];					// Version
	char token[32];						// Token
	unsigned int size;					// Firmware size (bytes)
	char md5[40];						// MD5 checksum
	
	unsigned int addr;					// Jump address
	
	unsigned char ota_start : 1;		// OTA start
	unsigned char ota_check : 1;		// OTA task check
	unsigned char ota_download_ok : 1;	// Download succeeded
	unsigned char ota_report_ok : 1;	// Status report succeeded
	unsigned char reverse : 4;

} OTA_INFO;

extern OTA_INFO ota_info;


unsigned char OTA_Authorization(char *ver, char *res, unsigned int et, char *access_key, char *token_buf, unsigned short token_buf_len);

unsigned char OTA_Check(char *dev_id, char *authorization);

unsigned char OTA_CheckToken(char *dev_id, char *token, char *authorization);

unsigned char OTA_Download_Range(char *token, char *md5, unsigned int size, const unsigned short bytes_range);

unsigned char OTA_Report(char *dev_id, char *token, char *authorization, int status);

void OTA_Jump(unsigned int addr);

void OTA_Clear(void);


#endif
