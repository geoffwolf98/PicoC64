#ifndef FTPSERVER_H
#define FTPSERVER_H
int ftp_start(void);
int ftp_poll(void);
void ftp_stop(void);
const char *ftp_status(void);
const char *ftp_client(void);
const char *ftp_last(void);
#endif
