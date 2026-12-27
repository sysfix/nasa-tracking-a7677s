/**
 * @file    hal_net.h
 * @brief   HAL - Network/TCP Abstraction
 */
#ifndef HAL_NET_H
#define HAL_NET_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void HAL_NET_Init(void);
void HAL_NET_NitzEnable(void);
int  HAL_NET_ActivatePdp(int pdpId);
int  HAL_NET_Connect(const char *host, int port);
void HAL_NET_Disconnect(void);
int  HAL_NET_Send(const uint8_t *data, uint32_t len);
int  HAL_NET_Recv(uint8_t *buf, uint32_t bufLen, uint32_t timeoutUs);
int  HAL_NET_IsConnected(void);
int  HAL_NET_GetCsq(uint8_t *csq);
void HAL_NET_SetNonBlocking(void);
int  HAL_NET_GetImei(char *outImei, uint32_t bufLen);
int  HAL_NET_GetIccid(char *outIccid, uint32_t bufLen);

/* SIM state (HAL_NET_GetSimState) */
#define HAL_SIM_READY     0   /* SIM ready */
#define HAL_SIM_LOCKED    1   /* Needs PIN / PUK / locked */
#define HAL_SIM_ABSENT    2   /* No SIM / removed / SIM error */
#define HAL_SIM_UNKNOWN  -1   /* Query failed */

/** Query SIM state (+CPIN). @return HAL_SIM_* */
int  HAL_NET_GetSimState(void);

/** Enable (1) / disable (0) cellular radio (CFUN 1 / 0). @return 0 on success */
int  HAL_NET_SetRadio(int on);
/** Airplane mode (CFUN=4: radio off, SIM kept) when on = 1; return to CFUN=1 when on = 0 */
int  HAL_NET_SetFlightMode(int on);

#ifdef __cplusplus
}
#endif

#endif /* HAL_NET_H */
