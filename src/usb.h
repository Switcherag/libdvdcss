/*****************************************************************************
 * usb.h: access to USB DVD drives through Linux usbfs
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

#ifndef DVDCSS_USB_H
#define DVDCSS_USB_H

#include "config.h"

#ifdef DVDCSS_USB

#include <stdint.h>

#include "dvdcss/dvdcss.h"
#include "device.h"

/* Target names handled by this backend:
 *   usbdvd:<fd>    a usbfs file descriptor opened by the caller, e.g. the one
 *                  Android's UsbDeviceConnection gives to an app
 *   usbdvd:<path>  a usbfs device node, e.g. usbdvd:/dev/bus/usb/001/005 */
#define DVDCSS_USB_PREFIX "usbdvd:"

/* Flags stored in dvdcss->i_usb */
#define DVDCSS_USB_ACTIVE   0x1  /* the target is a USB drive */
#define DVDCSS_USB_OWN_FD   0x2  /* the descriptor was opened by libdvdcss */
#define DVDCSS_USB_REATTACH 0x4  /* libdvdcss detached the kernel driver */

int usb_is_target ( const char * );
int usb_open      ( dvdcss_t, const char * );
int usb_close     ( dvdcss_t );
int usb_seek      ( dvdcss_t, int );
int usb_read      ( dvdcss_t, void *, int );
int usb_readv     ( dvdcss_t, const struct iovec *, int );

/* Used by ioctl.c to send drive commands to a USB drive */
int usb_is_device ( int );
int usb_command   ( int, const uint8_t *, int, uint8_t *, int );

#endif /* DVDCSS_USB */

#endif /* DVDCSS_USB_H */
