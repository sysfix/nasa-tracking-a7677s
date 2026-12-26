#ifndef APP_SMS_H
#define APP_SMS_H

/**
 * Initialize data and default configuration for the SMS module.
 */
void SMS_Init(void);
/* Retry CNMI/text mode when the SIM is ready (called from SmsReceiverTask) */
int SMS_EnsureReady(void);

/**
 * Execute a command received from SMS or the Server.
 * @param body Command body with extra whitespace stripped.
 * @param src Command source ("SMS", "SMS_FLASH", "SERVER").
 */
void SMS_Command_Execute(const char *body, const char *src);

/**
 * Parse the SMS message body and call the matching command handler.
 * @param payload Full message content received from the URC.
 * @param source Message origin for debug logging.
 */
void SMS_ExtractAndExecuteSmsBody(const char *payload, const char *source);

#endif /* APP_SMS_H */
