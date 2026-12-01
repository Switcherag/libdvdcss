/*****************************************************************************
 * usb.c: access to USB DVD drives through Linux usbfs
 *****************************************************************************
 * This backend talks to a USB DVD drive directly from userspace, for systems
 * where no CD-ROM driver gives a /dev/sr0 device, such as Android: an app
 * gets a file descriptor for the drive from the system USB manager and hands
 * it to libdvdcss as the target "usbdvd:<fd>".
 *
 * USB DVD drives use the mass-storage "Bulk-Only Transport": each SCSI
 * command is sent in a 31-byte Command Block Wrapper on the bulk OUT
 * endpoint, followed by an optional data phase and a 13-byte Command Status
 * Wrapper on the bulk IN endpoint. Sector reads use READ(10); the CSS
 * commands themselves are built in ioctl.c, like for the other systems.
 *****************************************************************************
 * libdvdcss is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * libdvdcss is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with libdvdcss; if not, write to the Free Software Foundation, Inc.,
 * 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
 *****************************************************************************/

#include "config.h"

#ifdef DVDCSS_USB

#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <sys/types.h>
#include <linux/usbdevice_fs.h>

#include "dvdcss/dvdcss.h"
#include "common.h"
#include "css.h"
#include "libdvdcss.h"
#include "device.h"
#include "usb.h"

#define USB_DEVICE_MAJOR     189   /* char major of /dev/bus/usb/BBB/DDD */

#define MS_CLASS             0x08  /* mass storage */
#define MS_SUBCLASS_ATAPI    0x02  /* SFF-8020i: always 12-byte commands */
#define MS_SUBCLASS_SFF8070  0x05  /* SFF-8070i: always 12-byte commands */
#define MS_PROTOCOL_BULK     0x50  /* Bulk-Only Transport */

#define CBW_SIGNATURE        0x43425355  /* "USBC" */
#define CSW_SIGNATURE        0x53425355  /* "USBS" */
#define CBW_SIZE             31
#define CSW_SIZE             13

#define USB_CHUNK            16384  /* bytes per bulk transfer */
#define USB_MAX_BLOCKS       32     /* sectors per READ(10) */
#define USB_TIMEOUT          10000  /* ms, commands */
#define USB_READ_TIMEOUT     20000  /* ms, sector reads (disc spin-up) */
#define USB_READY_TRIES      60     /* x 500 ms waiting for the disc */

/* usb_scsi() results */
#define SCSI_OK               0
#define SCSI_CHECK_CONDITION -1     /* the drive refused the command */
#define SCSI_TRANSPORT_ERROR -2     /* USB failure, unplugged drive... */

typedef struct
{
    int          i_fd;
    unsigned int i_interface;
    unsigned int i_ep_in;
    unsigned int i_ep_out;
    int          b_atapi;     /* pad every command to 12 bytes */
} usb_drive_t;

static void set_le32( uint8_t *p, uint32_t i )
{
    p[0] = i; p[1] = i >> 8; p[2] = i >> 16; p[3] = i >> 24;
}

static uint32_t get_le32( const uint8_t *p )
{
    return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}

/*****************************************************************************
 * usb_find_drive: find the mass-storage interface and its bulk endpoints
 *****************************************************************************
 * Reading a usbfs descriptor returns the device descriptor followed by all
 * configuration descriptors, with their interfaces and endpoints. An
 * interface with the CD/DVD command set wins over other mass-storage ones,
 * e.g. the card reader of a combo device.
 *****************************************************************************/
static int usb_find_drive( int i_fd, usb_drive_t *p_drive )
{
    uint8_t p_desc[4096];
    ssize_t i_len, i;
    int b_storage = 0;
    int b_fallback = 0;
    usb_drive_t fallback;

    memset( p_drive, 0, sizeof( *p_drive ) );
    p_drive->i_fd = i_fd;

    if( lseek( i_fd, 0, SEEK_SET ) < 0 )
        return -1;
    i_len = read( i_fd, p_desc, sizeof( p_desc ) );
    if( i_len < 18 )
        return -1;

    for( i = p_desc[0]; i + 2 <= i_len && p_desc[i] >= 2; i += p_desc[i] )
    {
        const uint8_t *d = p_desc + i;

        if( i + d[0] > i_len )
            break;

        if( d[1] == 0x04 && d[0] >= 9 )                   /* interface */
        {
            b_storage = d[3] == 0 /* alternate setting */
                     && d[5] == MS_CLASS && d[7] == MS_PROTOCOL_BULK;
            if( b_storage )
            {
                p_drive->i_interface = d[2];
                p_drive->b_atapi = d[6] == MS_SUBCLASS_ATAPI
                                || d[6] == MS_SUBCLASS_SFF8070;
                p_drive->i_ep_in = p_drive->i_ep_out = 0;
            }
        }
        else if( d[1] == 0x05 && d[0] >= 7 && b_storage   /* endpoint */
              && ( d[3] & 0x03 ) == 0x02 )                /* bulk */
        {
            if( d[2] & 0x80 )
                p_drive->i_ep_in = d[2];
            else
                p_drive->i_ep_out = d[2];

            if( p_drive->i_ep_in && p_drive->i_ep_out )
            {
                if( p_drive->b_atapi )
                    return 0;
                if( !b_fallback )
                {
                    fallback = *p_drive;
                    b_fallback = 1;
                }
                b_storage = 0;
            }
        }
    }

    if( b_fallback )
    {
        *p_drive = fallback;
        return 0;
    }

    return -1;
}

/*****************************************************************************
 * Bulk-Only Transport
 *****************************************************************************/
static int usb_bulk( int i_fd, unsigned int i_ep, uint8_t *p_data, int i_len,
                     int i_timeout )
{
    int i_done = 0;

    while( i_done < i_len )
    {
        struct usbdevfs_bulktransfer bulk;
        int i_chunk = i_len - i_done < USB_CHUNK ? i_len - i_done : USB_CHUNK;
        int i_ret;

        bulk.ep = i_ep;
        bulk.len = i_chunk;
        bulk.timeout = i_timeout;
        bulk.data = p_data + i_done;

        i_ret = ioctl( i_fd, USBDEVFS_BULK, &bulk );
        if( i_ret < 0 )
        {
            if( errno == EINTR )
                continue;
            return -errno;
        }

        i_done += i_ret;
        if( i_ret < i_chunk )
            break;                       /* short packet: end of the data */
    }

    return i_done;
}

static void usb_clear_halt( int i_fd, unsigned int i_ep )
{
    ioctl( i_fd, USBDEVFS_CLEAR_HALT, &i_ep );
}

/* Bulk-Only Mass Storage Reset, then clear both endpoints */
static void usb_reset_recovery( const usb_drive_t *p_drive )
{
    struct usbdevfs_ctrltransfer ctrl;

    memset( &ctrl, 0, sizeof( ctrl ) );
    ctrl.bRequestType = 0x21;        /* class request to the interface */
    ctrl.bRequest = 0xff;
    ctrl.wIndex = p_drive->i_interface;
    ctrl.timeout = USB_TIMEOUT;

    ioctl( p_drive->i_fd, USBDEVFS_CONTROL, &ctrl );
    usb_clear_halt( p_drive->i_fd, p_drive->i_ep_in );
    usb_clear_halt( p_drive->i_fd, p_drive->i_ep_out );
}

/* Returns the CSW status (0: passed, 1: failed) or -1 on transport error;
 * *pi_received gets the number of bytes of the data phase */
static int usb_bot( const usb_drive_t *p_drive, const uint8_t *p_cdb,
                    int i_cdb_len, int b_in, uint8_t *p_data, int i_len,
                    int i_timeout, int *pi_received )
{
    static uint32_t i_last_tag;
    uint8_t p_cbw[CBW_SIZE] = { 0 };
    uint8_t p_csw[CSW_SIZE];
    uint32_t i_tag = ++i_last_tag;
    int i_fd = p_drive->i_fd;
    int i_received = 0;
    int i_ret;

    set_le32( p_cbw, CBW_SIGNATURE );
    set_le32( p_cbw + 4, i_tag );
    set_le32( p_cbw + 8, i_len );
    p_cbw[12] = b_in ? 0x80 : 0x00;
    p_cbw[14] = p_drive->b_atapi ? 12 : i_cdb_len;
    memcpy( p_cbw + 15, p_cdb, i_cdb_len );

    if( usb_bulk( i_fd, p_drive->i_ep_out, p_cbw, CBW_SIZE, i_timeout )
         != CBW_SIZE )
    {
        usb_reset_recovery( p_drive );
        return -1;
    }

    if( i_len > 0 )
    {
        unsigned int i_ep = b_in ? p_drive->i_ep_in : p_drive->i_ep_out;

        i_ret = usb_bulk( i_fd, i_ep, p_data, i_len, i_timeout );
        if( i_ret == -EPIPE )
        {
            usb_clear_halt( i_fd, i_ep );   /* the CSW tells what happened */
        }
        else if( i_ret < 0 )
        {
            usb_reset_recovery( p_drive );
            return -1;
        }
        else
        {
            i_received = i_ret;
        }
    }

    i_ret = usb_bulk( i_fd, p_drive->i_ep_in, p_csw, CSW_SIZE, i_timeout );
    if( i_ret == -EPIPE )
    {
        usb_clear_halt( i_fd, p_drive->i_ep_in );
        i_ret = usb_bulk( i_fd, p_drive->i_ep_in, p_csw, CSW_SIZE, i_timeout );
    }

    if( i_ret != CSW_SIZE || get_le32( p_csw ) != CSW_SIGNATURE
         || get_le32( p_csw + 4 ) != i_tag || p_csw[12] > 1 )
    {
        usb_reset_recovery( p_drive );     /* phase error or garbage */
        return -1;
    }

    if( pi_received )
        *pi_received = i_received;
    return p_csw[12];
}

/* Sends one SCSI command; when the drive refuses it, *pi_sense gets the
 * sense key, ASC and ASCQ as 0xKKAAQQ (0 when unknown). *pi_received gets
 * the number of bytes the drive returned. */
static int usb_scsi( const usb_drive_t *p_drive, const uint8_t *p_cdb,
                     int i_cdb_len, int b_in, uint8_t *p_data, int i_len,
                     int i_timeout, int *pi_sense, int *pi_received )
{
    static const uint8_t p_request_sense[6] = { 0x03, 0, 0, 0, 18, 0 };
    uint8_t p_sense[18] = { 0 };
    int i_ret;

    if( pi_sense )
        *pi_sense = 0;
    if( pi_received )
        *pi_received = 0;

    i_ret = usb_bot( p_drive, p_cdb, i_cdb_len, b_in, p_data, i_len,
                     i_timeout, pi_received );
    if( i_ret < 0 )
        return SCSI_TRANSPORT_ERROR;
    if( i_ret == 0 )
        return SCSI_OK;

    if( usb_bot( p_drive, p_request_sense, sizeof( p_request_sense ), 1,
                 p_sense, sizeof( p_sense ), USB_TIMEOUT, NULL ) == 0
     && pi_sense )
    {
        *pi_sense = ( ( p_sense[2] & 0x0f ) << 16 ) | ( p_sense[12] << 8 )
                  | p_sense[13];
    }

    return SCSI_CHECK_CONDITION;
}

/*****************************************************************************
 * Interface ownership
 *****************************************************************************/
static int usb_claim( dvdcss_t dvdcss, const usb_drive_t *p_drive )
{
    unsigned int i_interface = p_drive->i_interface;
    struct usbdevfs_ioctl command;

    /* Already ours when the caller claimed it, e.g. Android's
     * UsbDeviceConnection.claimInterface( interface, true ) */
    if( ioctl( p_drive->i_fd, USBDEVFS_CLAIMINTERFACE, &i_interface ) == 0 )
        return 0;

    if( errno != EBUSY )
        goto error;

    /* The kernel usb-storage driver holds the drive: detach it */
    command.ifno = p_drive->i_interface;
    command.ioctl_code = USBDEVFS_DISCONNECT;
    command.data = NULL;
    if( ioctl( p_drive->i_fd, USBDEVFS_IOCTL, &command ) < 0
     || ioctl( p_drive->i_fd, USBDEVFS_CLAIMINTERFACE, &i_interface ) < 0 )
        goto error;

    dvdcss->i_usb |= DVDCSS_USB_REATTACH;
    return 0;

error:
    print_error( dvdcss, "cannot claim USB interface %u (%s)",
                 p_drive->i_interface, strerror( errno ) );
    return -1;
}

static void usb_release( dvdcss_t dvdcss, const usb_drive_t *p_drive )
{
    unsigned int i_interface = p_drive->i_interface;

    ioctl( p_drive->i_fd, USBDEVFS_RELEASEINTERFACE, &i_interface );

    if( dvdcss->i_usb & DVDCSS_USB_REATTACH )
    {
        struct usbdevfs_ioctl command;

        command.ifno = p_drive->i_interface;
        command.ioctl_code = USBDEVFS_CONNECT;
        command.data = NULL;
        ioctl( p_drive->i_fd, USBDEVFS_IOCTL, &command );
    }
}

/* Waits while the drive spins the disc up */
static int usb_wait_ready( dvdcss_t dvdcss, const usb_drive_t *p_drive )
{
    static const uint8_t p_test_unit_ready[6] = { 0x00 };
    const struct timespec wait = { 0, 500000000 };
    int i, i_sense;

    for( i = 0; i < USB_READY_TRIES; i++ )
    {
        switch( usb_scsi( p_drive, p_test_unit_ready, 6, 0, NULL, 0,
                          USB_TIMEOUT, &i_sense, NULL ) )
        {
            case SCSI_OK:
                return 0;
            case SCSI_TRANSPORT_ERROR:
                print_error( dvdcss, "USB drive is not responding" );
                return -1;
        }

        if( ( i_sense >> 8 ) == 0x023a )
        {
            print_error( dvdcss, "no disc in the USB drive" );
            return -1;
        }

        print_debug( dvdcss, "USB drive not ready (sense %06x), waiting",
                     i_sense );
        nanosleep( &wait, NULL );
    }

    print_error( dvdcss, "USB drive did not become ready" );
    return -1;
}

/*****************************************************************************
 * Public functions
 *****************************************************************************/
int usb_is_target( const char *psz_target )
{
    return psz_target != NULL
        && !strncmp( psz_target, DVDCSS_USB_PREFIX,
                     sizeof( DVDCSS_USB_PREFIX ) - 1 );
}

int usb_is_device( int i_fd )
{
    struct stat info;

    return fstat( i_fd, &info ) == 0 && S_ISCHR( info.st_mode )
        && major( info.st_rdev ) == USB_DEVICE_MAJOR;
}

int usb_open( dvdcss_t dvdcss, const char *psz_target )
{
    static const uint8_t p_inquiry[6] = { 0x12, 0, 0, 0, 36, 0 };
    const char *psz_name = psz_target + sizeof( DVDCSS_USB_PREFIX ) - 1;
    uint8_t p_info[36] = { 0 };
    usb_drive_t drive;
    char *psz_end;
    long i_fd;

    dvdcss->i_usb = DVDCSS_USB_ACTIVE;

    i_fd = strtol( psz_name, &psz_end, 10 );
    if( *psz_name == '\0' || *psz_end != '\0' || i_fd < 0 || i_fd > INT_MAX )
    {
        i_fd = open( psz_name, O_RDWR | O_CLOEXEC );
        if( i_fd < 0 )
        {
            print_error( dvdcss, "failed to open USB device %s (%s)",
                         psz_name, strerror( errno ) );
            dvdcss->i_usb = 0;
            return -1;
        }
        dvdcss->i_usb |= DVDCSS_USB_OWN_FD;
    }
    dvdcss->i_fd = i_fd;

    if( !usb_is_device( dvdcss->i_fd )
     || usb_find_drive( dvdcss->i_fd, &drive ) < 0 )
    {
        print_error( dvdcss, "%s is not a USB mass-storage drive",
                     psz_target );
        goto error;
    }

    if( usb_claim( dvdcss, &drive ) < 0 )
        goto error;

    if( usb_scsi( &drive, p_inquiry, 6, 1, p_info, sizeof( p_info ),
                  USB_TIMEOUT, NULL, NULL ) == SCSI_OK )
    {
        print_debug( dvdcss, "USB drive: %.8s %.16s, device type %d",
                     p_info + 8, p_info + 16, p_info[0] & 0x1f );
        if( ( p_info[0] & 0x1f ) != 0x05 )
            print_debug( dvdcss, "warning: USB device is not a CD/DVD drive" );
    }

    if( usb_wait_ready( dvdcss, &drive ) < 0 )
    {
        /* An interface claimed by the caller stays the caller's */
        if( dvdcss->i_usb & ( DVDCSS_USB_OWN_FD | DVDCSS_USB_REATTACH ) )
            usb_release( dvdcss, &drive );
        goto error;
    }

    dvdcss->i_pos = 0;
    return 0;

error:
    if( dvdcss->i_usb & DVDCSS_USB_OWN_FD )
        close( dvdcss->i_fd );
    dvdcss->i_fd = -1;
    dvdcss->i_usb = 0;
    return -1;
}

int usb_close( dvdcss_t dvdcss )
{
    /* A descriptor given by the caller stays open and claimed: the caller
     * owns it and closes it when playback is over. */
    if( dvdcss->i_usb & DVDCSS_USB_OWN_FD )
    {
        usb_drive_t drive;

        if( usb_find_drive( dvdcss->i_fd, &drive ) == 0 )
            usb_release( dvdcss, &drive );
        close( dvdcss->i_fd );
    }

    dvdcss->i_fd = -1;
    dvdcss->i_usb = 0;
    return 0;
}

int usb_seek( dvdcss_t dvdcss, int i_blocks )
{
    dvdcss->i_pos = i_blocks;
    return dvdcss->i_pos;
}

int usb_read( dvdcss_t dvdcss, void *p_buffer, int i_blocks )
{
    uint8_t *p_data = p_buffer;
    usb_drive_t drive;
    int i_done = 0;

    if( dvdcss->i_pos < 0 || usb_find_drive( dvdcss->i_fd, &drive ) < 0 )
    {
        print_error( dvdcss, "read error" );
        return -1;
    }

    while( i_done < i_blocks )
    {
        uint32_t i_lba = dvdcss->i_pos;
        int i_count = i_blocks - i_done < USB_MAX_BLOCKS ? i_blocks - i_done
                                                          : USB_MAX_BLOCKS;
        const uint8_t p_read10[10] = { 0x28, 0,
            i_lba >> 24, i_lba >> 16, i_lba >> 8, i_lba,
            0, i_count >> 8, i_count, 0 };
        int i_sense, i_received, i_read;

        if( usb_scsi( &drive, p_read10, sizeof( p_read10 ), 1,
                      p_data + (size_t)i_done * DVDCSS_BLOCK_SIZE,
                      i_count * DVDCSS_BLOCK_SIZE, USB_READ_TIMEOUT,
                      &i_sense, &i_received ) != SCSI_OK )
        {
            print_error( dvdcss, "USB read error at block %d (sense %06x)",
                         dvdcss->i_pos, i_sense );
            return i_done > 0 ? i_done : -1;
        }

        /* Only count the sectors the drive really sent */
        i_read = i_received / DVDCSS_BLOCK_SIZE;
        dvdcss->i_pos += i_read;
        i_done += i_read;
        if( i_read < i_count )
        {
            print_error( dvdcss, "short USB read at block %d (%d of %d)",
                         dvdcss->i_pos, i_read, i_count );
            return i_done > 0 ? i_done : -1;
        }
    }

    return i_done;
}

int usb_readv( dvdcss_t dvdcss, const struct iovec *p_iovec, int i_blocks )
{
    int i, i_total = 0;

    for( i = 0; i < i_blocks; i++ )
    {
        int i_count = p_iovec[i].iov_len / DVDCSS_BLOCK_SIZE;
        int i_ret;

        if( i_count == 0 )
            continue;

        i_ret = usb_read( dvdcss, p_iovec[i].iov_base, i_count );
        if( i_ret < 0 )
            return i_total > 0 ? i_total : -1;

        i_total += i_ret;
        if( i_ret < i_count )
            break;
    }

    return i_total;
}

/* Sends a 12-byte MMC command built by ioctl.c */
int usb_command( int i_fd, const uint8_t *p_cdb, int b_write,
                 uint8_t *p_buffer, int i_len )
{
    usb_drive_t drive;

    if( usb_find_drive( i_fd, &drive ) < 0 )
        return -1;

    return usb_scsi( &drive, p_cdb, 12, !b_write, p_buffer, i_len,
                     USB_TIMEOUT, NULL, NULL ) == SCSI_OK ? 0 : -1;
}

#endif /* DVDCSS_USB */
