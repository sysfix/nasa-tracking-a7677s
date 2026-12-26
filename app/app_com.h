#ifndef APP_COM_H
#define APP_COM_H

/**
 * Configuration over the USB virtual COM port (module USB AT port).
 * Each typed line (terminated by Enter) is run as an SMS command
 * (na,... / sa,...), command source "COM"; the reply is printed back to the port.
 */
void COM_TaskStart(void);

#endif /* APP_COM_H */
