/**
 * \file            lwgps_opts.h
 * \brief           User configuration for lwgps
 */
#ifndef LWGPS_OPTS_HDR_H
#define LWGPS_OPTS_HDR_H

/* Enable double precision for lat/lon/alt */
#define LWGPS_CFG_DOUBLE                    1

/* Enable all main NMEA statements */
#define LWGPS_CFG_STATEMENT_GPGGA           1
#define LWGPS_CFG_STATEMENT_GPGSA           1
#define LWGPS_CFG_STATEMENT_GPRMC           1
#define LWGPS_CFG_STATEMENT_GPGSV           1
#define LWGPS_CFG_STATEMENT_GPGSV_SAT_DET   1

/* Disable uBlox PUBX extensions */
#define LWGPS_CFG_STATEMENT_PUBX            0
#define LWGPS_CFG_STATEMENT_PUBX_TIME       0

/* Enable CRC check */
#define LWGPS_CFG_CRC                       1

/* Disable status callback (simpler API) */
#define LWGPS_CFG_STATUS                    0

/* Disable distance/bearing (not needed, saves code size) */
#define LWESP_CFG_DISTANCE_BEARING          0

#endif /* LWGPS_OPTS_HDR_H */
