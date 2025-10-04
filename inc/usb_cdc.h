#ifndef __USB_CDC_H__
#define __USB_CDC_H__

#include <stdint.h>

#include "pico/stdlib.h"
#include "mobility_packets.h"

#define USB_CDC_RX_BUFFER_SIZE (1024)

bool usb_cdc_send_feedback_packet(MobilityFeedbackPacket* pkt);
bool usb_cdc_send_state_packet(MobilityStatePacket* pkt);

bool usb_cdc_receive_command_packet(MobilityCommandPacket* command_packet, uint32_t timeout_ms);
bool usb_cdc_receive_init_packet(MobilityInitPacket* init_packet, uint32_t timeout_ms);



#endif // __USB_CDC_H__