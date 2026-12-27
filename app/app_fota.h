#ifndef APP_FOTA_H
#define APP_FOTA_H

/* FOTA_Request results */
#define FOTA_REQ_OK       0  /* Request accepted, background download started */
#define FOTA_REQ_BAD_URL -1  /* URL empty / too long / malformed */
#define FOTA_REQ_BUSY    -2  /* Another update session is already running */
#define FOTA_REQ_NO_TASK -3  /* Could not create the FOTA task */

/**
 * Request a firmware update from a URL. Filename customer_app.bin → application
 * update; any other name (e.g. system_patch.bin) → system update (adiff delta package).
 * Returns immediately; download + verify + reset run in a dedicated task.
 * @param url http:// | https:// | ftp:// | ftps:// (missing scheme → default http://)
 * @param notifyPhone Phone number that receives the result SMS (NULL/"" if not needed)
 * @param notifyServer 1 if the command came from the Server: result is reported to the Server
 *                     (retrieved with FOTA_TakeServerResult)
 * @return FOTA_REQ_*
 */
int FOTA_Request(const char *url, const char *notifyPhone, int notifyServer);

/**
 * Take the pending FOTA result to report to the Server (each result can be taken only once).
 * Called from the NASA task (the only task that writes the Server socket).
 * @return 1 if a result is available (copied into out), 0 if none
 */
int FOTA_TakeServerResult(char *out, int outsz);

/** @return 1 if an update session is active (waiting / downloading), 0 if idle */
int FOTA_IsBusy(void);

#endif /* APP_FOTA_H */
