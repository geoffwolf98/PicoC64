#ifndef FTPSERVER_H
#define FTPSERVER_H
#include <stdint.h>
#include "picoc64_features.h"
#if PICOC64_WIFI
int ftp_start(void);
int ftp_poll(void);
void ftp_stop(void);
const char *ftp_status(void);
const char *ftp_client(void);
const char *ftp_last(void);
uint32_t ftp_country_code(void);   // CYW43 country code from country= in /config_ftp.conf (worldwide if not set)
const char *ftp_country(void);     // "GB", or "" when not set (valid after ftp_start or ftp_country_code)
#endif
#endif
