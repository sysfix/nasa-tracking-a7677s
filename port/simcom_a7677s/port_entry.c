/**
 * @file    port_entry.c
 * @brief   SIMCom OpenSDK application entry (A7677S)
 *
 * The kernel finds the userSpaceEntry table in section .userSpaceRegTable then creates the
 * userSpaceMain task that runs userSpace_Main(). Here only the SDK function table is loaded (ApiMapInit)
 * then control is passed to the application's APP_Main().
 *
 * When upgrading the SDK: compare userSpaceEntry_t and ApiMapInit in sc_lib/<module>/inc/api_map.h
 * (and the new SDK's sc_application.c sample) against this file.
 */

#include <stddef.h>

#include "api_map.h"
#include "app_main.h"

#define USERSPACE_REGTABLE_ATTR __attribute__((unused, section(".userSpaceRegTable")))
#define USERSPACE_MAIN_STACK    (1024 * 10)
#define USERSPACE_MAIN_PRIO     30

#ifndef APP_VERSION
#define APP_VERSION ""
#endif

void userSpace_Main(void *arg)
{
    ApiMapInit(arg);
    APP_Main();
}

userSpaceEntry_t userSpaceEntry USERSPACE_REGTABLE_ATTR = {
    NULL, NULL, USERSPACE_MAIN_STACK, USERSPACE_MAIN_PRIO, "userSpaceMain", userSpace_Main, APP_VERSION
};
