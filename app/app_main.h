/**
 * @file    app_main.h
 * @brief   Application entry point, called from port/<chip>/port_entry.c
 */
#ifndef APP_MAIN_H
#define APP_MAIN_H

/**
 * Initialize the application and create tasks. Called once after the SDK is ready
 * (on SIMCom: after ApiMapInit). Returns after the tasks have been created.
 */
void APP_Main(void);

#endif /* APP_MAIN_H */
