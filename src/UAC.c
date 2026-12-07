#include "UAC.h"
#include <stm32h750xx.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#define RX_FIFO_WORDS       168U
#define TX0_FIFO_WORDS       32U  // EP0 Control IN (0x80)
#define TX1_FIFO_WORDS        8U  // EP1 Feedback IN (0x81)
#define TX2_FIFO_WORDS       96U  // EP2 Isochronous Audio IN (0x82)

/* Helper macros for 16-bit and 24-bit little-endian fields */
#define LOBYTE(x)  ((uint8_t)((x) & 0x00FFU))
#define HIBYTE(x)  ((uint8_t)(((x) & 0xFF00U) >> 8U))
#define B3BYTE(x)  ((uint8_t)(((x) & 0xFF0000U) >> 16U))

#define USB_DEV       ((USB_OTG_DeviceTypeDef *)(USB_OTG_FS_PERIPH_BASE + USB_OTG_DEVICE_BASE))
#define USB_INEP(i)   ((USB_OTG_INEndpointTypeDef *)(USB_OTG_FS_PERIPH_BASE + USB_OTG_IN_ENDPOINT_BASE + ((i) * 0x20U)))
#define USB_OUTEP(i)  ((USB_OTG_OUTEndpointTypeDef *)(USB_OTG_FS_PERIPH_BASE + USB_OTG_OUT_ENDPOINT_BASE + ((i) * 0x20U)))
#define USB_FIFO(i)   (*(__IO uint32_t *)(USB_OTG_FS_PERIPH_BASE + USB_OTG_FIFO_BASE + ((i) * 0x1000U)))

#define UAC_RING_PAIRS 2048U
#define UAC_OUT_MAX_PACKET_BYTES 294U
#define UAC_IN_MAX_PACKET_BYTES 294U
#define UAC_IN_FRAMES_PER_PACKET 48U
#define UAC_IN_PACKET_BYTES (UAC_IN_FRAMES_PER_PACKET * 6U)

static int32_t uac_input_ring[UAC_RING_PAIRS * 2U];
static volatile uint32_t uac_input_head;
static volatile uint32_t uac_input_tail;
static volatile uint32_t uac_input_count;

static int32_t uac_output_ring[UAC_RING_PAIRS * 2U];
static volatile uint32_t uac_output_head;
static volatile uint32_t uac_output_tail;
static volatile uint32_t uac_output_count;

static bool uac_out_active;
static bool uac_in_active;
static bool uac_mute_state;

static void uac_arm_out_endpoint(uint32_t epnum, uint32_t xfer_size);
static void uac_ep0_send_next_chunk(void);
static void uac_ep0_arm_setup(void);

void UAC_Init(void) {
    memset(uac_input_ring, 0, sizeof(uac_input_ring));
    memset(uac_output_ring, 0, sizeof(uac_output_ring));
    uac_input_head = uac_input_tail = uac_input_count = 0U;
    uac_output_head = uac_output_tail = uac_output_count = 0U;
    uac_out_active = false;
    uac_in_active = false;
    uac_mute_state = false;
    RCC->AHB1ENR |= RCC_AHB1ENR_USB2OTGFSEN;

    // 48 MHz clock source
    // Enable HSI48 and wait for it to be ready
    RCC->CR |= RCC_CR_HSI48ON;
    while (!(RCC->CR & RCC_CR_HSI48RDY)) {
    }
    RCC->D2CCIP2R = (RCC->D2CCIP2R & ~RCC_D2CCIP2R_USBSEL) |
                    RCC_D2CCIP2R_USBSEL; // HSI48 is selector value 0b11

    RCC->APB1HENR |= RCC_APB1HENR_CRSEN;
    CRS->CFGR = (48000U - 1U) |
                (0x22U << CRS_CFGR_FELIM_Pos) |
                CRS_CFGR_SYNCSRC_1; // USB SOF, 1 kHz; divider is /1
    CRS->ICR = CRS_ICR_SYNCOKC | CRS_ICR_SYNCWARNC |
               CRS_ICR_ERRC | CRS_ICR_ESYNCC;
    CRS->CR |= CRS_CR_AUTOTRIMEN | CRS_CR_CEN;

    // Enable the USB regulator before checking that VDD33USB is ready.
    PWR->CR3 |= PWR_CR3_USBREGEN;
    while (!(PWR->CR3 & PWR_CR3_USB33RDY)) {
        __NOP();
    }
    PWR->CR3 |= PWR_CR3_USB33DEN;

    // GPIO Pins (GPIOA)
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    GPIOA->MODER = (GPIOA->MODER & ~((3U << (11U * 2U)) | (3U << (12U * 2U)))) |
                   (2U << (11U * 2U)) | (2U << (12U * 2U)); // PA11/PA12: alternate function
    GPIOA->OSPEEDR = (GPIOA->OSPEEDR & ~((3U << (11U * 2U)) | (3U << (12U * 2U)))) |
                     (3U << (11U * 2U)) | (3U << (12U * 2U)); // very-high-speed
    GPIOA->PUPDR &= ~((3U << (11U * 2U)) | (3U << (12U * 2U))); // no pull-up/down
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~((15U << (3U * 4U)) | (15U << (4U * 4U)))) |
                    (10U << (3U * 4U)) | (10U << (4U * 4U)); // AF10

    // core reset and PHY selection
    USB_OTG_FS->GUSBCFG |= USB_OTG_GUSBCFG_PHYSEL; // select embedded PHY
    USB_OTG_FS->GRSTCTL |= USB_OTG_GRSTCTL_CSRST; // reset core
    while (USB_OTG_FS->GRSTCTL & USB_OTG_GRSTCTL_CSRST) {
        __NOP();
    }
    USB_OTG_FS->GUSBCFG |= USB_OTG_GUSBCFG_FDMOD; // force device mode
    USB_OTG_FS->GUSBCFG =
        (USB_OTG_FS->GUSBCFG & ~USB_OTG_GUSBCFG_TRDT) |
        (6U << USB_OTG_GUSBCFG_TRDT_Pos);

    // disable VBUS sensing
    USB_OTG_FS->GCCFG &= ~USB_OTG_GCCFG_VBDEN;
    USB_OTG_FS->GOTGCTL |= USB_OTG_GOTGCTL_BVALOEN | USB_OTG_GOTGCTL_BVALOVAL; // enable B-peripheral session valid override
    USB_OTG_FS->GCCFG |= USB_OTG_GCCFG_PWRDWN; // activate the USB transceiver

    // Packet FIFO allocation
    uint32_t offset = 0;
    USB_OTG_FS->GRXFSIZ = RX_FIFO_WORDS; // RX FIFO size
    offset += RX_FIFO_WORDS;
    USB_OTG_FS->DIEPTXF0_HNPTXFSIZ = (TX0_FIFO_WORDS << 16U) | offset; // EP0 TX FIFO size
    offset += TX0_FIFO_WORDS;
    USB_OTG_FS->DIEPTXF[0] = (TX1_FIFO_WORDS << 16U) | offset; // EP1 TX FIFO size
    offset += TX1_FIFO_WORDS;
    USB_OTG_FS->DIEPTXF[1] = (TX2_FIFO_WORDS << 16U) | offset; // EP2 TX FIFO size
    offset += TX2_FIFO_WORDS;

    USB_OTG_FS->GRSTCTL = USB_OTG_GRSTCTL_TXFFLSH | (0x10U << USB_OTG_GRSTCTL_TXFNUM_Pos); // flush TX FIFO
    while (USB_OTG_FS->GRSTCTL & USB_OTG_GRSTCTL_TXFFLSH) {
        __NOP();
    }

    //device endpoint configuration
    USB_DEV->DCFG |= USB_OTG_DCFG_DSPD_0 | USB_OTG_DCFG_DSPD_1; // full speed device
    /* Unmask core enumeration and EP0 interrupts */
    USB_OTG_FS->GINTMSK = USB_OTG_GINTMSK_USBRST   |
                          USB_OTG_GINTMSK_ENUMDNEM |
                          USB_OTG_GINTMSK_RXFLVLM  |
                          USB_OTG_GINTMSK_OEPINT   |
                          USB_OTG_GINTMSK_IEPINT;
    /* Enable Global Interrupt bit in GAHBCFG */
    USB_OTG_FS->GAHBCFG |= USB_OTG_GAHBCFG_GINT;
    
    NVIC_EnableIRQ(OTG_FS_IRQn);
    NVIC_SetPriority(OTG_FS_IRQn, 5U);
    
    USB_DEV->DCTL &= ~USB_OTG_DCTL_SDIS; // enable USB device (1.5kOhm pull-up on D+ line engages and PC begins enumeration)

}

const uint8_t UAC_DeviceDescriptor[18] = {
    0x12,       // bLength: 18 bytes
    0x01,       // bDescriptorType: DEVICE (0x01)
    0x00, 0x02, // bcdUSB: USB 2.00 (runs at Full-Speed 12 Mbps)
    0x00,       // bDeviceClass: Defined at Interface level
    0x00,       // bDeviceSubClass: 0
    0x00,       // bDeviceProtocol: 0
    0x40,       // bMaxPacketSize0: 64 bytes for EP0
    0x83, 0x04, // idVendor: 0x0483 (STMicroelectronics test VID)
    0x40, 0x57, // idProduct: 0x5740 (Custom PID for dev/HIL)
    0x00, 0x01, // bcdDevice: Device release 1.00
    0x01,       // iManufacturer: String index 1
    0x02,       // iProduct: String index 2
    0x03,       // iSerialNumber: String index 3
    0x01        // bNumConfigurations: 1 configuration
};

#define UAC_TOTAL_CONFIG_LEN  193U  // Total byte length of the entire array below

const uint8_t UAC_ConfigDescriptor[UAC_TOTAL_CONFIG_LEN] = {
    /* --- 1. Standard Configuration Descriptor (9 bytes) --- */
    0x09,                               // bLength
    0x02,                               // bDescriptorType: CONFIGURATION
    LOBYTE(UAC_TOTAL_CONFIG_LEN),       // wTotalLength (low byte)
    HIBYTE(UAC_TOTAL_CONFIG_LEN),       // wTotalLength (high byte)
    0x03,                               // bNumInterfaces: 3 (AC=0, AS_OUT=1, AS_IN=2)
    0x01,                               // bConfigurationValue: 1
    0x00,                               // iConfiguration: None
    0x80,                               // bmAttributes: Bus-powered (0x80)
    0xFA,                               // bMaxPower: 500 mA (250 * 2mA)

    /* --- 2. Standard AC Interface Descriptor (Interface 0, 9 bytes) --- */
    0x09,                               // bLength
    0x04,                               // bDescriptorType: INTERFACE
    0x00,                               // bInterfaceNumber: 0
    0x00,                               // bAlternateSetting: 0
    0x00,                               // bNumEndpoints: 0 (uses EP0 only)
    0x01,                               // bInterfaceClass: AUDIO (0x01)
    0x01,                               // bInterfaceSubClass: AUDIOCONTROL (0x01)
    0x00,                               // bInterfaceProtocol: 0
    0x00,                               // iInterface: None

    /* --- 3. Class-Specific AC Interface Header (10 bytes) --- */
    0x0A,                               // bLength: 8 + 2 streaming interfaces = 10
    0x24,                               // bDescriptorType: CS_INTERFACE (0x24)
    0x01,                               // bDescriptorSubtype: HEADER (0x01)
    0x00, 0x01,                         // bcdADC: UAC 1.00
    0x3E, 0x00,                         // wTotalLength: 62 bytes (this header + all terminals/units)
    0x02,                               // bInCollection: 2 AudioStreaming interfaces
    0x01,                               // baInterfaceNr(1): Interface 1 (PC -> STM32)
    0x02,                               // baInterfaceNr(2): Interface 2 (STM32 -> PC)

    /* --- 4. OUT Path: Input Terminal 1 (USB Streaming -> STM32, 12 bytes) --- */
    0x0C,                               // bLength
    0x24,                               // bDescriptorType: CS_INTERFACE
    0x02,                               // bDescriptorSubtype: INPUT_TERMINAL (0x02)
    0x01,                               // bTerminalID: 1
    0x01, 0x01,                         // wTerminalType: USB Streaming (0x0101)
    0x00,                               // bAssocTerminal: None
    0x02,                               // bNrChannels: 2 (Stereo)
    0x03, 0x00,                         // wChannelConfig: Left Front (0x01) | Right Front (0x02)
    0x00,                               // iChannelNames: None
    0x00,                               // iTerminal: None

    /* --- 5. OUT Path: Feature Unit 2 (Mute Control, 10 bytes) --- */
    0x0A,                               // bLength: 7 + (2 + 1) * 1 = 10
    0x24,                               // bDescriptorType: CS_INTERFACE
    0x06,                               // bDescriptorSubtype: FEATURE_UNIT (0x06)
    0x02,                               // bUnitID: 2
    0x01,                               // bSourceID: Connected to Terminal 1
    0x01,                               // bControlSize: 1 byte per channel
    0x01,                               // bmaControls(0) Master: Mute supported (bit 0)
    0x00,                               // bmaControls(1) Left: None
    0x00,                               // bmaControls(2) Right: None
    0x00,                               // iFeature: None

    /* --- 6. OUT Path: Output Terminal 3 (Pedal DSP Input, 9 bytes) --- */
    0x09,                               // bLength
    0x24,                               // bDescriptorType: CS_INTERFACE
    0x03,                               // bDescriptorSubtype: OUTPUT_TERMINAL (0x03)
    0x03,                               // bTerminalID: 3
    0x01, 0x03,                         // wTerminalType: Speaker (0x0301) - standard PC playback target
    0x00,                               // bAssocTerminal: None
    0x02,                               // bSourceID: Connected to Feature Unit 2
    0x00,                               // iTerminal: None

    /* --- 7. IN Path: Input Terminal 4 (Pedal DSP Output, 12 bytes) --- */
    0x0C,                               // bLength
    0x24,                               // bDescriptorType: CS_INTERFACE
    0x02,                               // bDescriptorSubtype: INPUT_TERMINAL
    0x04,                               // bTerminalID: 4
    0x03, 0x06,                         // wTerminalType: Line Connector (0x0603)
    0x00,                               // bAssocTerminal: None
    0x02,                               // bNrChannels: 2 (Stereo)
    0x03, 0x00,                         // wChannelConfig: Left + Right
    0x00,                               // iChannelNames: None
    0x00,                               // iTerminal: None

    /* --- 8. IN Path: Output Terminal 5 (USB Streaming -> PC, 9 bytes) --- */
    0x09,                               // bLength
    0x24,                               // bDescriptorType: CS_INTERFACE
    0x03,                               // bDescriptorSubtype: OUTPUT_TERMINAL
    0x05,                               // bTerminalID: 5
    0x01, 0x01,                         // wTerminalType: USB Streaming (0x0101)
    0x00,                               // bAssocTerminal: None
    0x04,                               // bSourceID: Connected to Terminal 4
    0x00,                               // iTerminal: None

    /* --- 9. Interface 1, Alt 0: Zero-Bandwidth Idle (9 bytes) --- */
    0x09, 0x04,                         // bLength, INTERFACE
    0x01,                               // bInterfaceNumber: 1
    0x00,                               // bAlternateSetting: 0
    0x00,                               // bNumEndpoints: 0
    0x01, 0x02, 0x00,                   // Class: AUDIO (0x01), SubClass: AUDIOSTREAMING (0x02)
    0x00,                               // iInterface

    /* --- 10. Interface 1, Alt 1: Active Audio OUT Stream (9 bytes) --- */
    0x09, 0x04,                         // bLength, INTERFACE
    0x01,                               // bInterfaceNumber: 1
    0x01,                               // bAlternateSetting: 1
    0x02,                               // bNumEndpoints: 2 (Audio OUT 0x01 + Feedback IN 0x81)
    0x01, 0x02, 0x00,                   // Class: AUDIO, SubClass: AUDIOSTREAMING
    0x00,                               // iInterface

    /* --- 11. Class-Specific AS General Descriptor (7 bytes) --- */
    0x07, 0x24, 0x01,                   // bLength, CS_INTERFACE, AS_GENERAL (0x01)
    0x01,                               // bTerminalLink: Connects to Input Terminal 1
    0x01,                               // bDelay: 1 frame internal delay
    0x01, 0x00,                         // wFormatTag: PCM (0x0001)

    /* --- 12. Class-Specific Format Type I Descriptor (11 bytes) --- */
    0x0B, 0x24, 0x02,                   // bLength, CS_INTERFACE, FORMAT_TYPE (0x02)
    0x01,                               // bFormatType: FORMAT_TYPE_I (0x01)
    0x02,                               // bNrChannels: 2 (Stereo)
    0x03,                               // bSubframeSize: 3 bytes per sample (24-bit packed)
    0x18,                               // bBitResolution: 24 bits
    0x01,                               // bSamFreqType: 1 discrete sample rate
    0x80, 0xBB, 0x00,                   // tSamFreq: 48000 Hz (0x00BB80 in 3-byte little-endian)

    /* --- 13. Standard Isochronous Audio OUT Endpoint (9 bytes) --- */
    0x09, 0x05,                         // bLength, ENDPOINT (0x05)
    0x01,                               // bEndpointAddress: OUT Endpoint 1 (0x01)
    0x05,                               // bmAttributes: Isochronous (0x01) | Asynchronous (0x04)
    0x26, 0x01,                         // wMaxPacketSize: 294 bytes (0x0126) = 49 samples * 6 bytes
    0x01,                               // bInterval: 1 ms (every Full-Speed frame)
    0x00,                               // bRefresh: 0
    0x81,                               // bSynchAddress: Feedback endpoint 0x81

    /* --- 14. Class-Specific Isochronous Audio Data Endpoint (7 bytes) --- */
    0x07, 0x25, 0x01,                   // bLength, CS_ENDPOINT (0x25), EP_GENERAL (0x01)
    0x00,                               // bmAttributes: No sampling freq control needed (fixed 48k)
    0x00,                               // bLockDelayUnits: 0
    0x00, 0x00,                         // wLockDelay: 0

    /* --- 15. Standard Isochronous Feedback IN Endpoint (9 bytes) --- */
    0x09, 0x05,                         // bLength, ENDPOINT
    0x81,                               // bEndpointAddress: IN Endpoint 1 (0x81)
    0x11,                               // bmAttributes: Isochronous (0x01) | Feedback usage (0x10)
    0x03, 0x00,                         // wMaxPacketSize: 3 bytes (10.14 fixed-point format)
    0x01,                               // bInterval: 1 ms
    0x04,                               // bRefresh: 2^4 = 16 ms feedback update period
    0x00,                               // bSynchAddress: 0

    /* --- 16. Interface 2, Alt 0: Zero-Bandwidth Idle (9 bytes) --- */
    0x09, 0x04,                         // bLength, INTERFACE
    0x02,                               // bInterfaceNumber: 2
    0x00,                               // bAlternateSetting: 0
    0x00,                               // bNumEndpoints: 0
    0x01, 0x02, 0x00,                   // Class: AUDIO, SubClass: AUDIOSTREAMING
    0x00,                               // iInterface

    /* --- 17. Interface 2, Alt 1: Active Audio IN Stream (9 bytes) --- */
    0x09, 0x04,                         // bLength, INTERFACE
    0x02,                               // bInterfaceNumber: 2
    0x01,                               // bAlternateSetting: 1
    0x01,                               // bNumEndpoints: 1 (Audio IN 0x82)
    0x01, 0x02, 0x00,                   // Class: AUDIO, SubClass: AUDIOSTREAMING
    0x00,                               // iInterface

    /* --- 18. Class-Specific AS General Descriptor (7 bytes) --- */
    0x07, 0x24, 0x01,                   // bLength, CS_INTERFACE, AS_GENERAL
    0x05,                               // bTerminalLink: Connects to Output Terminal 5
    0x01,                               // bDelay: 1 frame
    0x01, 0x00,                         // wFormatTag: PCM (0x0001)

    /* --- 19. Class-Specific Format Type I Descriptor (11 bytes) --- */
    0x0B, 0x24, 0x02,                   // bLength, CS_INTERFACE, FORMAT_TYPE
    0x01,                               // bFormatType: FORMAT_TYPE_I
    0x02,                               // bNrChannels: 2 (Stereo)
    0x03,                               // bSubframeSize: 3 bytes (24-bit)
    0x18,                               // bBitResolution: 24 bits
    0x01,                               // bSamFreqType: 1 discrete sample rate
    0x80, 0xBB, 0x00,                   // tSamFreq: 48000 Hz

    /* --- 20. Standard Isochronous Audio IN Endpoint (9 bytes) --- */
    0x09, 0x05,                         // bLength, ENDPOINT
    0x82,                               // bEndpointAddress: IN Endpoint 2 (0x82)
    0x05,                               // bmAttributes: Isochronous (0x01) | Asynchronous (0x04)
    LOBYTE(UAC_IN_MAX_PACKET_BYTES), HIBYTE(UAC_IN_MAX_PACKET_BYTES), // 294-byte maximum; payload is 48 frames
    0x01,                               // bInterval: 1 ms
    0x00,                               // bRefresh: 0
    0x00,                               // bSynchAddress: 0

    /* --- 21. Class-Specific Isochronous Audio Data Endpoint (7 bytes) --- */
    0x07, 0x25, 0x01,                   // bLength, CS_ENDPOINT, EP_GENERAL
    0x00,                               // bmAttributes
    0x00,                               // bLockDelayUnits
    0x00, 0x00                          // wLockDelay
};

/* Index 0: Supported Language ID (English US = 0x0409) */
const uint8_t UAC_LangIDDescriptor[4] = {
    0x04, 0x03, 0x09, 0x04
};

/* Index 2: Product Name ("STM32 Reverb HIL") */
const uint8_t UAC_ProductStringDescriptor[34] = {
    34, 0x03, // bLength = 2 + (16 chars * 2), bDescriptorType = STRING (0x03)
    'S',0, 'T',0, 'M',0, '3',0, '2',0, ' ',0,
    'R',0, 'e',0, 'v',0, 'e',0, 'r',0, 'b',0, ' ',0,
    'H',0, 'I',0, 'L',0
};

const uint8_t UAC_ManufacturerStringDescriptor[18] = {
    18, 0x03,
    'S',0, 'T',0, 'M',0, 'i',0, 'c',0, 'r',0, 'o',0, ' ',0,
};

const uint8_t UAC_SerialStringDescriptor[18] = {
    18, 0x03,
    'U',0, 'A',0, 'C',0, '-',0, 'H',0, '7',0, '5',0, '0',0
};

static void uac_on_usb_reset(void)
{
    /* Reset device address to 0 */
    USB_DEV->DCFG &= ~USB_OTG_DCFG_DAD;

    /* Flush all TX and RX FIFOs */
    USB_OTG_FS->GRSTCTL = USB_OTG_GRSTCTL_TXFFLSH | (0x10U << USB_OTG_GRSTCTL_TXFNUM_Pos);
    while (USB_OTG_FS->GRSTCTL & USB_OTG_GRSTCTL_TXFFLSH) {}
    USB_OTG_FS->GRSTCTL = USB_OTG_GRSTCTL_RXFFLSH;
    while (USB_OTG_FS->GRSTCTL & USB_OTG_GRSTCTL_RXFFLSH) {}

    /* Unmask EP0 IN and OUT interrupts */
    USB_DEV->DAINTMSK = (1U << 0) | (1U << 1) | (1U << 2) |
                        (1U << 16) | (1U << 17); // EP0 plus audio EP1/EP2

    /* Unmask Transfer Complete (XFRC) and Setup Phase Done (STUP) on OUT endpoints */
    USB_DEV->DOEPMSK = USB_OTG_DOEPMSK_XFRCM | USB_OTG_DOEPMSK_STUPM;

    /* Unmask Transfer Complete (XFRC) on IN endpoints */
    USB_DEV->DIEPMSK = USB_OTG_DIEPMSK_XFRCM;

    USB_INEP(0)->DIEPINT = 0xFB7FU;
    USB_OUTEP(0)->DOEPINT = 0xFB7FU;
    USB_INEP(0)->DIEPCTL = USB_OTG_DIEPCTL_USBAEP;
    USB_OUTEP(0)->DOEPCTL = USB_OTG_DOEPCTL_USBAEP;
    uac_ep0_arm_setup();
}

static void uac_ep0_arm_setup(void)
{
    USB_OUTEP(0)->DOEPTSIZ = (3U << USB_OTG_DOEPTSIZ_STUPCNT_Pos) |
                             (1U << USB_OTG_DOEPTSIZ_PKTCNT_Pos) |
                             (3U * 8U);
    USB_OUTEP(0)->DOEPCTL |= USB_OTG_DOEPCTL_EPENA |
                             USB_OTG_DOEPCTL_CNAK |
                             USB_OTG_DOEPCTL_USBAEP;
}

static void uac_on_enum_done(void)
{
    /* MPSIZ = 00b sets EP0 max packet size to 64 bytes */
    USB_INEP(0)->DIEPCTL &= ~USB_OTG_DIEPCTL_MPSIZ;
    USB_DEV->DCTL |= USB_OTG_DCTL_CGINAK;
    uac_ep0_arm_setup();
}

__attribute__((weak)) void UAC_OnStreamStateChanged(bool out_active, bool in_active)
{
    (void)out_active;
    (void)in_active;
}

__attribute__((weak)) void UAC_OnVolumeOrMuteChanged(bool muted, int16_t volume_db)
{
    (void)muted;
    (void)volume_db;
}

static int32_t uac_sign_extend24(uint32_t value)
{
    value &= 0x00FFFFFFU;
    if ((value & 0x00800000U) != 0U) {
        value |= 0xFF000000U;
    }
    return (int32_t)value;
}

static uint32_t uac_24bit_from_sample(int32_t sample)
{
    if (sample > 8388607) {
        sample = 8388607;
    } else if (sample < -8388608) {
        sample = -8388608;
    }
    return (uint32_t)sample & 0x00FFFFFFU;
}

static void uac_drain_audio_out_fifo(uint32_t byte_count)
{
    uint8_t packet[UAC_OUT_MAX_PACKET_BYTES];
    uint32_t copy_bytes = (byte_count < UAC_OUT_MAX_PACKET_BYTES)
                        ? byte_count : UAC_OUT_MAX_PACKET_BYTES;
    uint32_t offset = 0U;

    while (offset < copy_bytes) {
        uint32_t word = USB_FIFO(0);
        uint32_t count = ((copy_bytes - offset) < 4U) ? (copy_bytes - offset) : 4U;
        for (uint32_t i = 0U; i < count; i++) {
            packet[offset++] = (uint8_t)((word >> (i * 8U)) & 0xFFU);
        }
    }

    uint32_t complete_frames = copy_bytes / 6U;
    for (uint32_t frame = 0U; frame < complete_frames; frame++) {
        if (uac_input_count < UAC_RING_PAIRS) {
            uint32_t byte_offset = frame * 6U;
            uint32_t left = (uint32_t)packet[byte_offset] |
                            ((uint32_t)packet[byte_offset + 1U] << 8U) |
                            ((uint32_t)packet[byte_offset + 2U] << 16U);
            uint32_t right = (uint32_t)packet[byte_offset + 3U] |
                             ((uint32_t)packet[byte_offset + 4U] << 8U) |
                             ((uint32_t)packet[byte_offset + 5U] << 16U);
            uac_input_ring[(uac_input_head * 2U)] = uac_mute_state ? 0 : uac_sign_extend24(left);
            uac_input_ring[(uac_input_head * 2U) + 1U] = uac_mute_state ? 0 : uac_sign_extend24(right);
            uac_input_head = (uac_input_head + 1U) % UAC_RING_PAIRS;
            uac_input_count++;
        }
    }
    if (uac_out_active) {
        uac_arm_out_endpoint(1U, UAC_OUT_MAX_PACKET_BYTES);
    }
}

static void uac_arm_out_endpoint(uint32_t epnum, uint32_t xfer_size)
{
    USB_OUTEP(epnum)->DOEPTSIZ = (1U << USB_OTG_DOEPTSIZ_PKTCNT_Pos) | xfer_size;
    if (((USB_DEV->DSTS >> USB_OTG_DSTS_FNSOF_Pos) & 1U) == 0U) {
        USB_OUTEP(epnum)->DOEPCTL |= USB_OTG_DOEPCTL_SODDFRM;
    } else {
        USB_OUTEP(epnum)->DOEPCTL |= USB_OTG_DOEPCTL_SD0PID_SEVNFRM;
    }
    USB_OUTEP(epnum)->DOEPCTL |= USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_CNAK;
}

static void uac_arm_in_endpoint(uint32_t epnum, uint32_t xfer_size)
{
    USB_INEP(epnum)->DIEPTSIZ = (1U << USB_OTG_DIEPTSIZ_PKTCNT_Pos) | xfer_size;
    if (((USB_DEV->DSTS >> USB_OTG_DSTS_FNSOF_Pos) & 1U) == 0U) {
        USB_INEP(epnum)->DIEPCTL |= USB_OTG_DIEPCTL_SODDFRM;
    } else {
        USB_INEP(epnum)->DIEPCTL |= USB_OTG_DIEPCTL_SD0PID_SEVNFRM;
    }
    USB_INEP(epnum)->DIEPCTL |= USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_CNAK;
}

static void uac_fill_audio_in_endpoint(void)
{
    uint8_t packet[UAC_IN_PACKET_BYTES];
    memset(packet, 0, sizeof(packet));

    uint32_t frames = (uac_output_count < UAC_IN_FRAMES_PER_PACKET)
                        ? uac_output_count : UAC_IN_FRAMES_PER_PACKET;
    for (uint32_t frame = 0U; frame < frames; frame++) {
        int32_t left = uac_output_ring[(uac_output_tail * 2U)];
        int32_t right = uac_output_ring[(uac_output_tail * 2U) + 1U];
        uac_output_tail = (uac_output_tail + 1U) % UAC_RING_PAIRS;
        uac_output_count--;

        uint32_t left24 = uac_24bit_from_sample(left);
        uint32_t right24 = uac_24bit_from_sample(right);
        uint32_t offset = frame * 6U;
        packet[offset] = (uint8_t)left24;
        packet[offset + 1U] = (uint8_t)(left24 >> 8U);
        packet[offset + 2U] = (uint8_t)(left24 >> 16U);
        packet[offset + 3U] = (uint8_t)right24;
        packet[offset + 4U] = (uint8_t)(right24 >> 8U);
        packet[offset + 5U] = (uint8_t)(right24 >> 16U);
    }
    uac_arm_in_endpoint(2U, UAC_IN_PACKET_BYTES);

    for (uint32_t offset = 0U; offset < UAC_IN_PACKET_BYTES;) {
        uint32_t word = 0U;
        uint32_t count = ((UAC_IN_PACKET_BYTES - offset) < 4U)
                       ? (UAC_IN_PACKET_BYTES - offset) : 4U;
        for (uint32_t i = 0U; i < count; i++) {
            word |= (uint32_t)packet[offset++] << (i * 8U);
        }
        USB_FIFO(2) = word;
    }
}

static void uac_send_feedback(void)
{
    uint32_t feedback = (48U << 14U); // 48 samples per full-speed frame, 10.14 fixed-point
    uac_arm_in_endpoint(1U, 3U);
    USB_FIFO(1) = feedback;
}

static void uac_set_interface_alt(uint8_t iface, uint8_t alt)
{
    if (iface == 1U) {
        uac_out_active = (alt == 1U);
        if (!uac_out_active) {
            USB_OUTEP(1)->DOEPCTL |= USB_OTG_DOEPCTL_SNAK;
        } else {
            USB_OUTEP(1)->DOEPCTL = USB_OTG_DOEPCTL_USBAEP |
                                    UAC_OUT_MAX_PACKET_BYTES |
                                    (1U << USB_OTG_DOEPCTL_EPTYP_Pos);
            uac_arm_out_endpoint(1U, UAC_OUT_MAX_PACKET_BYTES);

            USB_INEP(1)->DIEPCTL = USB_OTG_DIEPCTL_USBAEP |
                                   3U |
                                   (1U << USB_OTG_DIEPCTL_EPTYP_Pos) |
                                   (1U << USB_OTG_DIEPCTL_TXFNUM_Pos);
            uac_send_feedback();
        }
    } else if (iface == 2U) {
        uac_in_active = (alt == 1U);
        if (!uac_in_active) {
            USB_INEP(2)->DIEPCTL |= USB_OTG_DIEPCTL_SNAK;
        } else {
            USB_INEP(2)->DIEPCTL = USB_OTG_DIEPCTL_USBAEP |
                                   UAC_IN_MAX_PACKET_BYTES |
                                   (1U << USB_OTG_DIEPCTL_EPTYP_Pos) |
                                   (2U << USB_OTG_DIEPCTL_TXFNUM_Pos);
            uac_fill_audio_in_endpoint();
        }
    }
    UAC_OnStreamStateChanged(uac_out_active, uac_in_active);
}

typedef struct __attribute__((packed)) {
    uint8_t  bmRequestType;
    uint8_t  bRequest;
    uint16_t wValue;
    uint16_t wIndex;
    uint16_t wLength;
} usb_setup_t;

static usb_setup_t setup_pkt;
static uint8_t ep0_rx_buf[64];

static void uac_arm_out_endpoint(uint32_t epnum, uint32_t xfer_size);
static void uac_set_interface_alt(uint8_t iface, uint8_t alt);

uint32_t UAC_AvailableInputSamples(void)
{
    return uac_input_count;
}

uint32_t UAC_ReadInputSamples(int32_t *dst_interleaved, uint32_t sample_pairs)
{
    if (dst_interleaved == NULL || sample_pairs == 0U) {
        return 0U;
    }

    __disable_irq();
    uint32_t count = (sample_pairs < uac_input_count) ? sample_pairs : uac_input_count;
    for (uint32_t i = 0U; i < count; i++) {
        dst_interleaved[(i * 2U)] = uac_input_ring[(uac_input_tail * 2U)];
        dst_interleaved[(i * 2U) + 1U] = uac_input_ring[(uac_input_tail * 2U) + 1U];
        uac_input_tail = (uac_input_tail + 1U) % UAC_RING_PAIRS;
    }
    uac_input_count -= count;
    __enable_irq();
    return count;
}

uint32_t UAC_WriteOutputSamples(const int32_t *src_interleaved, uint32_t sample_pairs)
{
    if (src_interleaved == NULL || sample_pairs == 0U) {
        return 0U;
    }

    __disable_irq();
    uint32_t free_pairs = UAC_RING_PAIRS - uac_output_count;
    uint32_t count = (sample_pairs < free_pairs) ? sample_pairs : free_pairs;
    for (uint32_t i = 0U; i < count; i++) {
        uac_output_ring[(uac_output_head * 2U)] = src_interleaved[(i * 2U)];
        uac_output_ring[(uac_output_head * 2U) + 1U] = src_interleaved[(i * 2U) + 1U];
        uac_output_head = (uac_output_head + 1U) % UAC_RING_PAIRS;
    }
    uac_output_count += count;
    __enable_irq();
    return count;
}

bool UAC_IsStreamActive(void)
{
    return uac_out_active || uac_in_active;
}

bool UAC_AreBothStreamsActive(void)
{
    return uac_out_active && uac_in_active;
}

void UAC_DeInit(void)
{
    NVIC_DisableIRQ(OTG_FS_IRQn);
    USB_DEV->DCTL |= USB_OTG_DCTL_SDIS;
    USB_OTG_FS->GAHBCFG &= ~USB_OTG_GAHBCFG_GINT;
    uac_out_active = false;
    uac_in_active = false;
    UAC_OnStreamStateChanged(false, false);
}

static void uac_handle_rxflvl(void)
{
    /* Pop the top status word from the RX FIFO */
    uint32_t status = USB_OTG_FS->GRXSTSP;
    uint32_t epnum  = (status & USB_OTG_GRXSTSP_EPNUM_Msk) >> USB_OTG_GRXSTSP_EPNUM_Pos;
    uint32_t bcnt   = (status & USB_OTG_GRXSTSP_BCNT_Msk)  >> USB_OTG_GRXSTSP_BCNT_Pos;
    uint32_t pktsts = (status & USB_OTG_GRXSTSP_PKTSTS_Msk)>> USB_OTG_GRXSTSP_PKTSTS_Pos;

    uint32_t word_cnt = (bcnt + 3U) / 4U;

    if (pktsts == 6U) {
        /* PKTSTS = 6: SETUP data packet received (always 8 bytes = 2 words) */
        uint32_t *dst = (uint32_t *)&setup_pkt;
        for (uint32_t i = 0; i < word_cnt; i++) {
            dst[i] = USB_FIFO(0);
        }
    } else if (pktsts == 2U) {
        /* PKTSTS = 2: OUT data packet received */
        if (epnum == 0U) {
            uint32_t *dst = (uint32_t *)ep0_rx_buf;
            for (uint32_t i = 0; i < word_cnt; i++) {
                dst[i] = USB_FIFO(0);
            }
        } else if (epnum == 1U) {
            /* Isochronous Audio OUT packet -> drain into your audio ring buffer */
            uac_drain_audio_out_fifo(bcnt);
        }
    } else {
        /* Other status packets (e.g., SETUP complete = 4, OUT complete = 3) have bcnt = 0 */
        for (uint32_t i = 0; i < word_cnt; i++) {
            (void)USB_FIFO(0);
        }
    }
}

static const uint8_t *ep0_tx_ptr = NULL;
static uint32_t       ep0_tx_rem = 0;
static bool           ep0_need_zlp = false;

static void uac_ep0_start_in(const uint8_t *data, uint32_t len, uint16_t wLength)
{
    /* Never send more bytes than the host requested in wLength */
    if (len > wLength) {
        len = wLength;
    }

    ep0_tx_ptr = data;
    ep0_tx_rem = len;
    /* If exact multiple of 64 bytes and shorter than wLength, a trailing ZLP is required */
    ep0_need_zlp = (len > 0U) && ((len % 64U) == 0U) && (len < wLength);

    uac_ep0_send_next_chunk();
}

static void uac_ep0_send_next_chunk(void)
{
    uint32_t chunk = (ep0_tx_rem > 64U) ? 64U : ep0_tx_rem;

    /* Program transfer size and packet count for EP0 IN */
    USB_INEP(0)->DIEPTSIZ = (1U << USB_OTG_DIEPTSIZ_PKTCNT_Pos) | chunk;
    USB_INEP(0)->DIEPCTL |= USB_OTG_DIEPCTL_EPENA | USB_OTG_DIEPCTL_CNAK;

    /* Push 32-bit words into EP0 TX FIFO */
    uint32_t words = (chunk + 3U) / 4U;
    for (uint32_t i = 0; i < words; i++) {
        uint32_t w = 0;
        for (uint32_t b = 0; b < 4U && ((i * 4U + b) < chunk); b++) {
            w |= ((uint32_t)ep0_tx_ptr[i * 4U + b]) << (b * 8U);
        }
        USB_FIFO(0) = w;
    }

    ep0_tx_ptr += chunk;
    ep0_tx_rem -= chunk;
}

static void uac_process_setup(void)
{
    uint8_t req_type = setup_pkt.bmRequestType & 0x60U; // Bits [6:5]: 0x00=Standard, 0x20=Class

    if (req_type == 0x00U) {
        /* --- STANDARD USB REQUESTS --- */
        switch (setup_pkt.bRequest) {
            case 0x00U: { // GET_STATUS
                static const uint8_t status[2] = {0x00U, 0x00U};
                uac_ep0_start_in(status, sizeof(status), setup_pkt.wLength);
                break;
            }
            case 0x06U: { // GET_DESCRIPTOR
                uint8_t desc_type  = (uint8_t)(setup_pkt.wValue >> 8U);
                uint8_t desc_index = (uint8_t)(setup_pkt.wValue & 0xFFU);

                if (desc_type == 0x01U) {
                    uac_ep0_start_in(UAC_DeviceDescriptor, sizeof(UAC_DeviceDescriptor), setup_pkt.wLength);
                } else if (desc_type == 0x02U) {
                    uac_ep0_start_in(UAC_ConfigDescriptor, sizeof(UAC_ConfigDescriptor), setup_pkt.wLength);
                } else if (desc_type == 0x03U) {
                    if (desc_index == 0U) {
                        uac_ep0_start_in(UAC_LangIDDescriptor, sizeof(UAC_LangIDDescriptor), setup_pkt.wLength);
                    } else if (desc_index == 1U) {
                        uac_ep0_start_in(UAC_ManufacturerStringDescriptor,
                                          sizeof(UAC_ManufacturerStringDescriptor),
                                          setup_pkt.wLength);
                    } else if (desc_index == 2U) {
                        uac_ep0_start_in(UAC_ProductStringDescriptor,
                                          sizeof(UAC_ProductStringDescriptor),
                                          setup_pkt.wLength);
                    } else if (desc_index == 3U) {
                        uac_ep0_start_in(UAC_SerialStringDescriptor,
                                          sizeof(UAC_SerialStringDescriptor),
                                          setup_pkt.wLength);
                    } else {
                        USB_INEP(0)->DIEPCTL |= USB_OTG_DIEPCTL_STALL;
                    }
                } else {
                    USB_INEP(0)->DIEPCTL |= USB_OTG_DIEPCTL_STALL;
                }
                break;
            }
            case 0x05U: { // SET_ADDRESS
                /* Note: On STM32 OTG_FS, write DAD immediately BEFORE sending the Status ZLP! */
                uint32_t addr = (uint32_t)(setup_pkt.wValue & 0x7FU);
                USB_DEV->DCFG = (USB_DEV->DCFG & ~USB_OTG_DCFG_DAD) | (addr << USB_OTG_DCFG_DAD_Pos);
                uac_ep0_start_in(NULL, 0U, 0U); // Status ZLP
                break;
            }
            case 0x09U: { // SET_CONFIGURATION
                uac_ep0_start_in(NULL, 0U, 0U); // Status ZLP
                break;
            }
            case 0x0BU: { // SET_INTERFACE (Host switches Alt 0 <-> Alt 1 to start/stop audio)
                uint8_t iface = (uint8_t)(setup_pkt.wIndex & 0xFFU);
                uint8_t alt   = (uint8_t)(setup_pkt.wValue & 0xFFU);
                uac_set_interface_alt(iface, alt);
                uac_ep0_start_in(NULL, 0U, 0U); // Status ZLP
                break;
            }
            default:
                USB_INEP(0)->DIEPCTL |= USB_OTG_DIEPCTL_STALL;
                break;
        }
    } else if (req_type == 0x20U) {
        /* --- UAC 1.0 CLASS-SPECIFIC REQUESTS (Feature Unit 2 Mute) --- */
        if (setup_pkt.bRequest == 0x81U) {        // GET_CUR
            uac_ep0_start_in((const uint8_t *)&uac_mute_state, 1U, setup_pkt.wLength);
        } else if (setup_pkt.bRequest == 0x01U) { // SET_CUR (1-byte payload arrives in OUT stage)
            USB_OUTEP(0)->DOEPTSIZ = (1U << USB_OTG_DOEPTSIZ_PKTCNT_Pos) | 64U;
            USB_OUTEP(0)->DOEPCTL |= USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_CNAK;
        } else {
            USB_INEP(0)->DIEPCTL |= USB_OTG_DIEPCTL_STALL;
        }
    }
}

void UAC_IRQHandler(void)
{
    uint32_t gintsts = USB_OTG_FS->GINTSTS & USB_OTG_FS->GINTMSK;

    if (gintsts & USB_OTG_GINTSTS_USBRST) {
        USB_OTG_FS->GINTSTS = USB_OTG_GINTSTS_USBRST;
        uac_on_usb_reset();
    }

    if (gintsts & USB_OTG_GINTSTS_ENUMDNE) {
        USB_OTG_FS->GINTSTS = USB_OTG_GINTSTS_ENUMDNE;
        uac_on_enum_done();
    }

    /* Drain ALL queued packets in RX FIFO while RXFLVL is asserted */
    while (USB_OTG_FS->GINTSTS & USB_OTG_GINTSTS_RXFLVL) {
        uac_handle_rxflvl();
    }

    /* OUT Endpoint Interrupts */
    if (gintsts & USB_OTG_GINTSTS_OEPINT) {
        uint32_t daint = USB_DEV->DAINT & USB_DEV->DAINTMSK;
        if (daint & (1U << 16)) { // OUT EP0
            uint32_t doepint = USB_OUTEP(0)->DOEPINT & USB_DEV->DOEPMSK;
            if (doepint & USB_OTG_DOEPINT_STUP) {
                USB_OUTEP(0)->DOEPINT = USB_OTG_DOEPINT_STUP;
                uac_process_setup();
            }
            if (doepint & USB_OTG_DOEPINT_XFRC) {
                USB_OUTEP(0)->DOEPINT = USB_OTG_DOEPINT_XFRC;
                /* If a Control Write (SET_CUR) just received its data payload, send Status ZLP */
                if ((setup_pkt.bmRequestType & 0x80U) == 0U && setup_pkt.wLength > 0U) {
                    if (setup_pkt.bRequest == 0x01U) {
                        uac_mute_state = (ep0_rx_buf[0] != 0U);
                        UAC_OnVolumeOrMuteChanged(uac_mute_state, 0);
                    }
                    uac_ep0_start_in(NULL, 0U, 0U);
                }
                /* Re-arm EP0 OUT for the next SETUP packet */
                uac_on_enum_done();
            }
        }

        if (daint & (1U << 17)) { // OUT EP1 isochronous audio
            uint32_t doepint = USB_OUTEP(1)->DOEPINT;
            USB_OUTEP(1)->DOEPINT = doepint;
        }
    }

    /* IN Endpoint Interrupts */
    if (gintsts & USB_OTG_GINTSTS_IEPINT) {
        uint32_t daint = USB_DEV->DAINT & USB_DEV->DAINTMSK;
        if (daint & (1U << 0)) { // IN EP0
            uint32_t diepint = USB_INEP(0)->DIEPINT & USB_DEV->DIEPMSK;
            if (diepint & USB_OTG_DIEPINT_XFRC) {
                USB_INEP(0)->DIEPINT = USB_OTG_DIEPINT_XFRC;
                if (ep0_tx_rem > 0U) {
                    uac_ep0_send_next_chunk();
                } else if (ep0_need_zlp) {
                    ep0_need_zlp = false;
                    uac_ep0_send_next_chunk(); // Sends 0-byte ZLP
                } else {
                    /* Data IN stage complete -> arm EP0 OUT to receive the host's Status ZLP */
                    uac_on_enum_done();
                }
            }

        }
        if (daint & (1U << 1)) { // IN EP1 feedback
            USB_INEP(1)->DIEPINT = USB_INEP(1)->DIEPINT;
            if (uac_out_active) {
                uac_send_feedback();
            }
        }

        if (daint & (1U << 2)) { // IN EP2 audio
            USB_INEP(2)->DIEPINT = USB_INEP(2)->DIEPINT;
            if (uac_in_active) {
                uac_fill_audio_in_endpoint();
            }
        }
    }
}

void OTG_FS_IRQHandler(void)
{
    UAC_IRQHandler();
}