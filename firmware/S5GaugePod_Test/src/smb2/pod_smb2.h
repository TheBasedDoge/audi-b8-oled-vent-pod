/* Defines libsmb2's own build passes on the command line (tools/vendor_smb2.py). */
#ifndef POD_SMB2_H
#define POD_SMB2_H
#ifdef ESP_PLATFORM
#define HAVE_CONFIG_H 1
#define NEED_READV 1
#define NEED_WRITEV 1
#define NEED_GETLOGIN_R 1
#endif
#ifndef _U_
#define _U_ __attribute__((unused))
#endif
#pragma GCC diagnostic ignored "-Wall"
#pragma GCC diagnostic ignored "-Wextra"
#endif
