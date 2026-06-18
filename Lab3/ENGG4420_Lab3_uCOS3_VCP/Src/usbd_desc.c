/**
  ******************************************************************************
  * @file           : usbd_desc.c
  * @version        : v1.0_Cube
  * @brief          : This file implements the USB device descriptors.
  ******************************************************************************
  */

#include "usbd_core.h"
#include "usbd_desc.h"
#include "usbd_conf.h"

/* -------------------------------------------------------------------------- */
/*                               Private defines                               */
/* -------------------------------------------------------------------------- */

/* Common */
#define USBD_VID                          1155     /* 0x0483 (ST)           */
#define USBD_LANGID_STRING                1033     /* English (United States) */
#define USBD_MANUFACTURER_STRING          "STMicroelectronics"

/* HS */
#define USBD_PID_HS                       22336
#define USBD_PRODUCT_STRING_HS            "STM32 Virtual ComPort"
#define USBD_SERIALNUMBER_STRING_HS       "00000000001A"
#define USBD_CONFIGURATION_STRING_HS      "CDC Config"
#define USBD_INTERFACE_STRING_HS          "CDC Interface"

/* FS (kept for completeness; your app uses HS) */
#define USBD_PID_FS                       22336
#define USBD_PRODUCT_STRING_FS            "STM32 Virtual ComPort FS"
#define USBD_SERIALNUMBER_STRING_FS       "00000000001B"
#define USBD_CONFIGURATION_STRING_FS      "CDC Config FS"
#define USBD_INTERFACE_STRING_FS          "CDC Interface FS"

/* BOS size (for LPM) */
#define USB_SIZ_BOS_DESC                  0x0C

/* -------------------------------------------------------------------------- */
/*                       Private function prototypes                           */
/* -------------------------------------------------------------------------- */

/* HS callbacks */
static uint8_t *USBD_HS_DeviceDescriptor          (USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *USBD_HS_LangIDStrDescriptor       (USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *USBD_HS_ManufacturerStrDescriptor (USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *USBD_HS_ProductStrDescriptor      (USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *USBD_HS_SerialStrDescriptor       (USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *USBD_HS_ConfigStrDescriptor       (USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *USBD_HS_InterfaceStrDescriptor    (USBD_SpeedTypeDef speed, uint16_t *length);
#if (USBD_LPM_ENABLED == 1)
static uint8_t *USBD_HS_USR_BOSDescriptor         (USBD_SpeedTypeDef speed, uint16_t *length);
#endif

/* FS callbacks (defined for completeness) */
static uint8_t *USBD_FS_DeviceDescriptor          (USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *USBD_FS_LangIDStrDescriptor       (USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *USBD_FS_ManufacturerStrDescriptor (USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *USBD_FS_ProductStrDescriptor      (USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *USBD_FS_SerialStrDescriptor       (USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *USBD_FS_ConfigStrDescriptor       (USBD_SpeedTypeDef speed, uint16_t *length);
static uint8_t *USBD_FS_InterfaceStrDescriptor    (USBD_SpeedTypeDef speed, uint16_t *length);

/* -------------------------------------------------------------------------- */
/*                           Exported descriptor tables                        */
/* -------------------------------------------------------------------------- */

/* FS descriptor table (unused by your HS CDC, but valid if ever switched) */
USBD_DescriptorsTypeDef FS_Desc =
{
  USBD_FS_DeviceDescriptor,
  USBD_FS_LangIDStrDescriptor,
  USBD_FS_ManufacturerStrDescriptor,
  USBD_FS_ProductStrDescriptor,
  USBD_FS_SerialStrDescriptor,
  USBD_FS_ConfigStrDescriptor,
  USBD_FS_InterfaceStrDescriptor
#if (USBD_LPM_ENABLED == 1)
  , NULL /* No FS BOS/LPM in this lab */
#endif
};

/* HS descriptor table (active for your project) */
USBD_DescriptorsTypeDef HS_Desc =
{
  USBD_HS_DeviceDescriptor,
  USBD_HS_LangIDStrDescriptor,
  USBD_HS_ManufacturerStrDescriptor,
  USBD_HS_ProductStrDescriptor,
  USBD_HS_SerialStrDescriptor,
  USBD_HS_ConfigStrDescriptor,
  USBD_HS_InterfaceStrDescriptor
#if (USBD_LPM_ENABLED == 1)
  , USBD_HS_USR_BOSDescriptor
#endif
};

/* -------------------------------------------------------------------------- */
/*                               Static buffers                                */
/* -------------------------------------------------------------------------- */

#if defined ( __ICCARM__ )
  #pragma data_alignment=4
#endif
__ALIGN_BEGIN static uint8_t USBD_HS_DeviceDesc[USB_LEN_DEV_DESC] __ALIGN_END =
{
  0x12,                       /* bLength */
  USB_DESC_TYPE_DEVICE,       /* bDescriptorType */
#if (USBD_LPM_ENABLED == 1)
  0x01, 0x02,                 /* bcdUSB = 0x0201 (for LPM tests) */
#else
  0x00, 0x02,                 /* bcdUSB = 0x0200 */
#endif
  0x02,                       /* bDeviceClass    (CDC: IAD/CDC handled in configuration) */
  0x02,                       /* bDeviceSubClass */
  0x00,                       /* bDeviceProtocol */
  USB_MAX_EP0_SIZE,           /* bMaxPacketSize */
  LOBYTE(USBD_VID), HIBYTE(USBD_VID),       /* idVendor  */
  LOBYTE(USBD_PID_HS), HIBYTE(USBD_PID_HS), /* idProduct */
  0x00, 0x02,                 /* bcdDevice 2.00  */
  USBD_IDX_MFC_STR,           /* iManufacturer   */
  USBD_IDX_PRODUCT_STR,       /* iProduct        */
  USBD_IDX_SERIAL_STR,        /* iSerialNumber   */
  USBD_MAX_NUM_CONFIGURATION  /* bNumConfigurations */
};

#if (USBD_LPM_ENABLED == 1)
#if defined ( __ICCARM__ )
  #pragma data_alignment=4
#endif
__ALIGN_BEGIN static uint8_t USBD_HS_BOSDesc[USB_SIZ_BOS_DESC] __ALIGN_END =
{
  0x05,                       /* Length */
  USB_DESC_TYPE_BOS,          /* BOS */
  USB_SIZ_BOS_DESC, 0x00,     /* Total length */
  0x01,                       /* Num device caps */
  /* Device Capability (USB 2.0 LPM) */
  0x07,                       /* bLength */
  USB_DEVICE_CAPABITY_TYPE,   /* DEVICE CAPABILITY */
  0x02,                       /* USB2.0 Extension */
  0x02, 0x00, 0x00, 0x00      /* LPM bit set */
};
#endif /* USBD_LPM_ENABLED */

#if defined ( __ICCARM__ )
  #pragma data_alignment=4
#endif
__ALIGN_BEGIN static uint8_t USBD_LangIDDesc[USB_LEN_LANGID_STR_DESC] __ALIGN_END =
{
  USB_LEN_LANGID_STR_DESC,
  USB_DESC_TYPE_STRING,
  LOBYTE(USBD_LANGID_STRING),
  HIBYTE(USBD_LANGID_STRING)
};

#if defined ( __ICCARM__ )
  #pragma data_alignment=4
#endif
__ALIGN_BEGIN static uint8_t USBD_StrDesc[USBD_MAX_STR_DESC_SIZ] __ALIGN_END;

/* ------------------------------ FS device desc ----------------------------- */

#if defined ( __ICCARM__ )
  #pragma data_alignment=4
#endif
__ALIGN_BEGIN static uint8_t USBD_FS_DeviceDesc[USB_LEN_DEV_DESC] __ALIGN_END =
{
  0x12,                       /* bLength */
  USB_DESC_TYPE_DEVICE,       /* bDescriptorType */
  0x00, 0x02,                 /* bcdUSB 0x0200   */
  0x02,                       /* bDeviceClass    */
  0x02,                       /* bDeviceSubClass */
  0x00,                       /* bDeviceProtocol */
  USB_MAX_EP0_SIZE,           /* bMaxPacketSize  */
  LOBYTE(USBD_VID), HIBYTE(USBD_VID),
  LOBYTE(USBD_PID_FS), HIBYTE(USBD_PID_FS),
  0x00, 0x02,                 /* bcdDevice 2.00  */
  USBD_IDX_MFC_STR,
  USBD_IDX_PRODUCT_STR,
  USBD_IDX_SERIAL_STR,
  USBD_MAX_NUM_CONFIGURATION
};

/* -------------------------------------------------------------------------- */
/*                        Descriptor callback implementations                  */
/* -------------------------------------------------------------------------- */
/* HS */
static uint8_t *USBD_HS_DeviceDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  *length = sizeof(USBD_HS_DeviceDesc);
  return USBD_HS_DeviceDesc;
}

static uint8_t *USBD_HS_LangIDStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  *length = sizeof(USBD_LangIDDesc);
  return USBD_LangIDDesc;
}

static uint8_t *USBD_HS_ManufacturerStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  USBD_GetString((uint8_t*)USBD_MANUFACTURER_STRING, USBD_StrDesc, length);
  return USBD_StrDesc;
}

static uint8_t *USBD_HS_ProductStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  USBD_GetString((uint8_t*)USBD_PRODUCT_STRING_HS, USBD_StrDesc, length);
  return USBD_StrDesc;
}

static uint8_t *USBD_HS_SerialStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  USBD_GetString((uint8_t*)USBD_SERIALNUMBER_STRING_HS, USBD_StrDesc, length);
  return USBD_StrDesc;
}

static uint8_t *USBD_HS_ConfigStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  USBD_GetString((uint8_t*)USBD_CONFIGURATION_STRING_HS, USBD_StrDesc, length);
  return USBD_StrDesc;
}

static uint8_t *USBD_HS_InterfaceStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  USBD_GetString((uint8_t*)USBD_INTERFACE_STRING_HS, USBD_StrDesc, length);
  return USBD_StrDesc;
}

#if (USBD_LPM_ENABLED == 1)
static uint8_t *USBD_HS_USR_BOSDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  *length = sizeof(USBD_HS_BOSDesc);
  return USBD_HS_BOSDesc;
}
#endif

/* FS */
static uint8_t *USBD_FS_DeviceDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  *length = sizeof(USBD_FS_DeviceDesc);
  return USBD_FS_DeviceDesc;
}

static uint8_t *USBD_FS_LangIDStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  *length = sizeof(USBD_LangIDDesc);
  return USBD_LangIDDesc;
}

static uint8_t *USBD_FS_ManufacturerStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  USBD_GetString((uint8_t*)USBD_MANUFACTURER_STRING, USBD_StrDesc, length);
  return USBD_StrDesc;
}

static uint8_t *USBD_FS_ProductStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  USBD_GetString((uint8_t*)USBD_PRODUCT_STRING_FS, USBD_StrDesc, length);
  return USBD_StrDesc;
}

static uint8_t *USBD_FS_SerialStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  USBD_GetString((uint8_t*)USBD_SERIALNUMBER_STRING_FS, USBD_StrDesc, length);
  return USBD_StrDesc;
}

static uint8_t *USBD_FS_ConfigStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  USBD_GetString((uint8_t*)USBD_CONFIGURATION_STRING_FS, USBD_StrDesc, length);
  return USBD_StrDesc;
}

static uint8_t *USBD_FS_InterfaceStrDescriptor(USBD_SpeedTypeDef speed, uint16_t *length)
{
  (void)speed;
  USBD_GetString((uint8_t*)USBD_INTERFACE_STRING_FS, USBD_StrDesc, length);
  return USBD_StrDesc;
}

/* ------------------------------- End of File ------------------------------- */
