/**
 *@file usb_cdc.c
 * @author your name (you@domain.com)
 * @brief
 * @version 0.1
 * @date 2025-10-02
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "usb_cdc.h"
#include "tusb.h"

static uint8_t usb_cdc_rx_buffer[USB_CDC_RX_BUFFER_SIZE] = { 0 };
static size_t usb_cdc_rx_index = 0;

bool usb_cdc_send_feedback_packet(MobilityFeedbackPacket* pkt) {
 
     pkt->frame_start = FRAME_START;
     pkt->frame_end = FRAME_END;
 
     uint32_t bytes_written = tud_cdc_write(pkt, sizeof(MobilityFeedbackPacket));
     tud_cdc_write_flush();
 
     if (bytes_written != sizeof(MobilityFeedbackPacket)) {
         return false;
     } else {
         return true;
     }
 }

bool usb_cdc_send_state_packet(MobilityStatePacket* pkt) {
 
    pkt->frame_start = FRAME_START;
    pkt->frame_end = FRAME_END;

    uint32_t bytes_written = tud_cdc_write(pkt, sizeof(MobilityStatePacket));
    tud_cdc_write_flush();

    if (bytes_written != sizeof(MobilityStatePacket)) {
        return false;
    } else {
        return true;
    }
}
 
bool usb_cdc_receive_command_packet(MobilityCommandPacket* command_packet, uint32_t timeout_ms) {
     uint32_t start = to_ms_since_boot(get_absolute_time());
 
     while (to_ms_since_boot(get_absolute_time()) - start < timeout_ms) {
         tud_task();
 
         while (tud_cdc_available()) {
             uint8_t b;
             if (tud_cdc_read(&b, 1) == 1) {
                 usb_cdc_rx_buffer[usb_cdc_rx_index++] = b;
 
                 // prevent overflow
                 if (usb_cdc_rx_index >= USB_CDC_RX_BUFFER_SIZE) {
                     usb_cdc_rx_index = 0;
                 }
 
                 // Do we have enough for a packet?
                 if (usb_cdc_rx_index >= sizeof(MobilityCommandPacket)) {
                     // Try to interpret last N bytes as a packet
                     MobilityCommandPacket* pkt =
                         (MobilityCommandPacket*) (usb_cdc_rx_buffer + usb_cdc_rx_index - sizeof(MobilityCommandPacket));
 
                     if (pkt->frame_start == FRAME_START && pkt->frame_end == FRAME_END) {
                         // ✅ Valid packet found
 
                         usb_cdc_rx_index = 0; // reset for next packet
                         memcpy(command_packet, pkt, sizeof(MobilityCommandPacket));
                         return true;
                     } else {
                         // ❌ Not a valid packet, shift buffer to resync
                         // Move window forward by 1 byte
                         memmove(usb_cdc_rx_buffer, usb_cdc_rx_buffer + 1, --usb_cdc_rx_index);
                     }
                 }
             }
         }
     }
 
     return false; // timeout
}
 
bool usb_cdc_receive_init_packet(MobilityInitPacket *init_packet, uint32_t timeout_ms) {
     uint32_t start = to_ms_since_boot(get_absolute_time());
 
     while (to_ms_since_boot(get_absolute_time()) - start < timeout_ms) {
         tud_task();
 
         while (tud_cdc_available()) {
             uint8_t b;
             if (tud_cdc_read(&b, 1) == 1) {
                 usb_cdc_rx_buffer[usb_cdc_rx_index++] = b;
 
                 // prevent overflow
                 if (usb_cdc_rx_index >= USB_CDC_RX_BUFFER_SIZE) {
                     usb_cdc_rx_index = 0;
                 }
 
                 // Do we have enough for a packet?
                 if (usb_cdc_rx_index >= sizeof(MobilityInitPacket)) {
                     // Try to interpret last N bytes as a packet
                     MobilityInitPacket* pkt =
                         (MobilityInitPacket*) (usb_cdc_rx_buffer + usb_cdc_rx_index - sizeof(MobilityInitPacket));
 
                     if (pkt->frame_start == FRAME_START && pkt->frame_end == FRAME_END) {
                         // ✅ Valid packet found
                         usb_cdc_rx_index = 0; // reset for next packet
                         memcpy(init_packet, pkt, sizeof(MobilityInitPacket));
                         return true;
                     } else {
                         // ❌ Not a valid packet, shift buffer to resync
                         // Move window forward by 1 byte
                         memmove(usb_cdc_rx_buffer, usb_cdc_rx_buffer + 1, --usb_cdc_rx_index);
                     }
                 }
             }
         }
     }
 
     return false; // timeout
}

 