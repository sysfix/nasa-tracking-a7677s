#ifndef APP_BACKUP_H
#define APP_BACKUP_H

#include <stdint.h>

typedef struct {
    char     datetime[24];
    double   lat;
    double   lon;
    double   speedKph;
    uint32_t deviceStatus;
    uint8_t  csq;
    int      sats;
    double   totalKm;
    double   headingDeg;
    float    voltage;
    float    fuelRs232;
    float    fuelAF;
    float    temperature;
    uint8_t  used;
} BackupRecord_t;

/* `used` field value: the record is one fragment of a text frame (frames 5/6 stored while offline) */
#define BACKUP_KIND_TEXT   0xA5
#define BACKUP_TEXT_MAX    460   /* max length of one text frame */

void Backup_Init(void);
void Backup_Push(const BackupRecord_t *rec);
int  Backup_Pop(BackupRecord_t *out);      /* take + delete the oldest record (legacy) */
int  Backup_Peek(BackupRecord_t *out);     /* read the oldest record, do NOT delete */
int  Backup_CommitPop(void);               /* delete the head record after a successful send */
int  Backup_CommitPopN(int n);            /* delete the first n queue slots */
int  Backup_Count(void);

/**
 * Store 1 text frame (already packed) in the queue, keeping chronological order
 * with position records.
 * @return 0 if stored, -1 on error / too long
 */
int  Backup_PushText(const char *text);

/**
 * Assemble the text frame at the head of the queue (call when Backup_Peek returns a record with
 * used == BACKUP_KIND_TEXT).
 * @param slots [out] number of slots to Backup_CommitPopN after processing
 * @return 1: out contains a complete frame; 0: frame corrupt/incomplete, only drop `slots` slots;
 *         -1: read error, retry later
 */
int  Backup_PeekText(char *out, uint32_t outSize, int *slots);
void Backup_Clear(void);
/** Status for diagnostics: storage media (1 = SPI flash, 0 = EFS), pending slot count, flash write error count */
void Backup_GetStatus(int *useFlash, int *count, uint32_t *writeErrors);
void Backup_Flush(void);

/** Backup storage media currently in use (power LED indicates this value) */
#define BACKUP_MEDIA_NONE   0   /* current storage media is failing (no flash + EFS error) */
#define BACKUP_MEDIA_EFS    1   /* internal storage: file C:/rv26_bak.dat */
#define BACKUP_MEDIA_FLASH  2   /* external storage: SPI flash */
int  Backup_GetMedia(void);

/** Periodically save a snapshot (every 10 s) while tracking */
void Backup_OnTick(const BackupRecord_t *rec, uint32_t nowTick);

#endif /* APP_BACKUP_H */
