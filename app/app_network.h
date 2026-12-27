#ifndef APP_NETWORK_H
#define APP_NETWORK_H

#include <stdint.h>

/**
 * Activate the PDP context to prepare a network connection.
 * @param pdp_id PDP context ID (typically 1).
 * @return 0 on success, -1 on failure.
 */
int Network_ActivatePdp(int pdp_id);

/**
 * Perform DNS resolution and open a TCP connection to the server.
 * @param host Server IP or domain name.
 * @param port Server port.
 * @return 0 on success, -1 on failure.
 */
int Network_Connect(const char *host, int port);

/**
 * Close the current TCP connection and release the socket.
 */
void Network_Disconnect(void);

/**
 * Send a data string over the connected TCP socket.
 * @param data Character string to send.
 * @param len Data string length.
 * @return Number of bytes sent, or -1 on error.
 */
int Network_Send(const char *data, uint32_t len);

/**
 * Poll for incoming server data with select timeout=0.
 * Receive data, split lines, and execute the matching command.
 * @return 0 if operating normally, 1 if the connection was lost or the socket failed.
 */
int Network_RecvPoll(void);

/**
 * Check socket connection status.
 * @return 1 if the socket is valid, 0 if not connected or already closed.
 */
int Network_IsConnected(void);

#endif /* APP_NETWORK_H */
