/**
 * @file app_network.c
 * @brief TCP Network module -- NASA Tracking
 *
 * Note: This file does NOT #include simcom_api.h / simcom_tcpip.h directly.
 * All network interaction goes through HAL_NET_*.
 */
#include "hal/hal_log.h"
#include "hal/hal_os.h"
#include "hal/hal_net.h"
#include "app_config.h"
#include "app_cmd.h"
#include "app_nasa.h"
#include "app_network.h"
#include "app_fota.h"
#include "app_utils.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <errno.h>

char *strtok_r(char *str, const char *delim, char **saveptr);

/*
 * Internal socket fd -- connection state.
 * HAL_NET_* owns the real fd; this only tracks state.
 */
static int s_isConnected = 0;

/* Tick of the last byte received from the Server (or just after connect), to detect
 * a half-open connection: send still "succeeds" into the TCP buffer but never reaches the Server */
static uint32_t s_lastRxTick = 0;

/* Accumulate buffer: TCP is a stream; one command/ACK line may be split across segments */
static char s_rxAcc[NASA_SERVER_CMD_BUF_SIZE * 2];
static int  s_rxAccLen = 0;

static void DispatchRecvLines(char *recvbuf);

/* Server sometimes sends na,/sa, without \r\n -- flush a leftover buffer when idle */
static void FlushAccAsCompleteLine(void)
{
    static char lineBuf[sizeof(s_rxAcc)];
    int len = s_rxAccLen;

    if (len <= 0) return;
    if (len >= (int)sizeof(lineBuf)) len = (int)sizeof(lineBuf) - 1;
    memcpy(lineBuf, s_rxAcc, (size_t)len);
    lineBuf[len] = '\0';
    s_rxAccLen = 0;
    s_rxAcc[0] = '\0';
    HAL_LOG("[Network] Flush unterminated CMD (%d): %s", len, lineBuf);
    DispatchRecvLines(lineBuf);
}

static void ServerCmdReply(const char *reply, void *ctx)
{
    char out[400];
    int n;
    int ret;

    (void)ctx;
    if (!reply || !s_isConnected) return;

    n = snprintf(out, sizeof(out), "%s\r\n", reply);
    if (n <= 0) return;
    if (n >= (int)sizeof(out)) n = (int)sizeof(out) - 1;

    ret = Network_Send(out, (uint32_t)n);
    HAL_LOG("[Network] Reply ret=%d len=%d: %s", ret, n, reply);
}

static void EnsureNonBlocking(void)
{
    /* Non-blocking is set in HAL_NET_Connect via HAL_NET_SetNonBlocking */
    HAL_NET_SetNonBlocking();
}

int Network_ActivatePdp(int pdp_id)
{
    HAL_LOG("[Network] Activating PDP %d...", pdp_id);
    if (HAL_NET_ActivatePdp(pdp_id) == 0) {
        HAL_LOG("[Network] PDP OK");
        return 0;
    }
    HAL_LOG("[Network] PDP fail");
    return -1;
}

int Network_Connect(const char *host, int port)
{
    HAL_LOG("[Network] Connect %s:%d", host, port);

    /* Close the old connection if it still exists */
    if (s_isConnected) {
        HAL_NET_Disconnect();
        s_isConnected = 0;
        s_rxAccLen = 0;
    }

    if (HAL_NET_Connect(host, port) != 0) {
        HAL_LOG("[Network] Connect fail");
        return -1;
    }

    s_isConnected = 1;
    s_rxAccLen = 0;
    s_lastRxTick = GetTickNow();
    EnsureNonBlocking();
    HAL_LOG("[Network] Connected OK");
    return 0;
}

void Network_Disconnect(void)
{
    HAL_NET_Disconnect();
    s_isConnected = 0;
    s_rxAccLen = 0;
}

int Network_Send(const char *data, uint32_t len)
{
    uint32_t sent = 0;
    int retry = 0;

    if (!s_isConnected || !data || len == 0) return -1;

    /* Non-blocking socket: HAL_NET_Send may return partial / WOULDBLOCK */
    while (sent < len) {
        int ret = HAL_NET_Send((const uint8_t *)(data + sent), len - sent);
        if (ret > 0) {
            sent += (uint32_t)ret;
            retry = 0;
            continue;
        }
        if (++retry > 40) {
            /* Partial send -- TCP stream frame is broken; caller disconnects */
            HAL_LOG("[Network] Send fail after retry sent=%u/%u",
                    (unsigned)sent, (unsigned)len);
            return -1;
        }
        HAL_OS_TaskSleep(5); /* ~25ms */
    }
    return (int)len;
}

static void DispatchRecvLines(char *recvbuf)
{
    char *saveptr = NULL;
    char *line = strtok_r(recvbuf, "\r\n", &saveptr);

    while (line != NULL) {
        while (*line == ' ' || *line == '\t') line++;
        {
            char *end = line + strlen(line);
            while (end > line && (end[-1] == ' ' || end[-1] == '\t')) *--end = '\0';
        }
        if (*line != '\0') {
            if (strncmp(line, "!NASA", 5) == 0) {
                HAL_LOG("[Network] Route !NASA line");
                NASA_OnServerProtocolLine(line);
            } else {
                HAL_LOG("[Network] Route CMD line: %s", line);
                CMD_Execute(line, "SERVER", NULL, ServerCmdReply, NULL);
            }
        }
        line = strtok_r(NULL, "\r\n", &saveptr);
    }
}

/*
 * Push new data into the accumulate buffer and dispatch only complete lines
 * (ending with \r or \n). Leftover bytes are kept for the next TCP segment.
 */
static void AccumulateAndDispatch(const char *data, int len)
{
    int i;
    int lastTerm;

    if (len > (int)sizeof(s_rxAcc) - 1 - s_rxAccLen) {
        /* Buffer overflow -- abnormal data, flush everything */
        HAL_LOG("[Network] rx acc overflow (%d+%d), flush", s_rxAccLen, len);
        s_rxAccLen = 0;
        if (len > (int)sizeof(s_rxAcc) - 1) len = (int)sizeof(s_rxAcc) - 1;
    }
    memcpy(s_rxAcc + s_rxAccLen, data, (size_t)len);
    s_rxAccLen += len;
    s_rxAcc[s_rxAccLen] = '\0';

    /* Find the end of the last complete line */
    lastTerm = -1;
    for (i = s_rxAccLen - 1; i >= 0; i--) {
        if (s_rxAcc[i] == '\n' || s_rxAcc[i] == '\r') {
            lastTerm = i;
            break;
        }
    }
    if (lastTerm < 0) return; /* no complete line yet */

    {
        /* static: only the NASA task calls here; avoid using 2KB of stack */
        static char lineBuf[sizeof(s_rxAcc)];
        int completeLen = lastTerm + 1;
        memcpy(lineBuf, s_rxAcc, (size_t)completeLen);
        lineBuf[completeLen] = '\0';

        /* Keep the leftover (incomplete line) */
        s_rxAccLen -= completeLen;
        if (s_rxAccLen > 0) {
            memmove(s_rxAcc, s_rxAcc + completeLen, (size_t)s_rxAccLen);
        }
        s_rxAcc[s_rxAccLen] = '\0';

        DispatchRecvLines(lineBuf);
    }
}

int Network_RecvPoll(void)
{
    /* static: avoid using 1KB of stack when RecvPoll -> CMD -> CFG_Save nest */
    static char recvbuf[NASA_SERVER_CMD_BUF_SIZE];
    int recv_len;

    if (!s_isConnected) return 1;

    EnsureNonBlocking();

    /* FOTA result of na,33 sent from the Server (same as reporting the result over SMS) */
    {
        char fotaMsg[64];
        if (FOTA_TakeServerResult(fotaMsg, sizeof(fotaMsg))) {
            CMD_ReplyServer(fotaMsg, ServerCmdReply, NULL);
        }
    }

    /*
     * In SIMCom OpenSDK API sAPI_TcpipRecv:
     *   > 0 : Number of bytes read
     *     0 : Res OK, no new data
     *   < 0 : Socket error / closed
     */
    recv_len = HAL_NET_Recv((uint8_t *)recvbuf, sizeof(recvbuf) - 1,
                             NASA_SERVER_RECV_TIMEOUT_US);
    if (recv_len > 0) {
        recvbuf[recv_len] = '\0';
        s_lastRxTick = GetTickNow();
        HAL_LOG("[Network] Recv %d bytes: %s", recv_len, recvbuf);
        AccumulateAndDispatch(recvbuf, recv_len);
        return 0;
    }

    if (recv_len == 0) {
        /* Normal: no new bytes; if a command line is still missing \r\n then flush */
        if (s_rxAccLen > 0)
            FlushAccAsCompleteLine();
#if SERVER_SILENT_RECONNECT_SEC > 0
        /* Server only returns a login ACK: silent too long means the connection is dead
         * (carrier NAT dropped it without notice); disconnect to reconnect and log in again */
        if ((GetTickNow() - s_lastRxTick) >= (uint32_t)SERVER_SILENT_RECONNECT_SEC * HAL_TICKS_PER_SEC) {
            HAL_LOG("[Network] No data from Server for %ds -> reconnect", SERVER_SILENT_RECONNECT_SEC);
            HAL_NET_Disconnect();
            s_isConnected = 0;
            s_rxAccLen = 0;
            return 1;
        }
#endif
        return 0;
    }

    /* recv_len < 0: Socket error or disconnected */
    HAL_LOG("[Network] Socket error/closed (%d)", recv_len);
    s_isConnected = 0;
    return 1;
}

int Network_IsConnected(void)
{
    return (HAL_NET_IsConnected() && s_isConnected) ? 1 : 0;
}
