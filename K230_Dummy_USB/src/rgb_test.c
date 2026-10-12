#include "dummy_protocol.h"
#include "dummy_robot.h"
#ifdef DUMMY_USE_USBFS
#include "dummy_transport_usbfs.h"
#define dummy_backend_reconnect dummy_usbfs_reconnect
#else
#include "dummy_transport_libusb.h"
#define dummy_backend_reconnect dummy_libusb_reconnect
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define EXECUTE_OPTION "--execute-rgb-test"
#define EXECUTE_TOKEN "RGB_ONLY_NO_MOTION"

static void sleep_ms(unsigned delay_ms)
{
    struct timespec delay;
    delay.tv_sec = (time_t)(delay_ms / 1000u);
    delay.tv_nsec = (long)(delay_ms % 1000u) * 1000000L;
    nanosleep(&delay, NULL);
}

static int dry_run_packet(dummy_protocol_t *protocol, uint16_t endpoint,
                          const uint8_t *payload, size_t payload_length)
{
    uint8_t packet[DUMMY_MAX_USB_PACKET];
    size_t packet_length = 0u;
    uint16_t sequence = 0u;
    int rc = dummy_protocol_build_request(protocol, endpoint, payload,
                                          payload_length, 0u, packet,
                                          sizeof(packet), &packet_length,
                                          &sequence);
    (void)sequence;
    if (rc == DUMMY_OK) {
        dummy_hex_dump("DRY TX HEX:", packet, packet_length);
    }
    return rc;
}

static int run_dry_mode(void)
{
    dummy_protocol_t protocol;
    uint8_t enabled = 1u;
    uint8_t mode[4];
    int rc;

    printf("[DRY-RUN] no USB device will be opened\n");
    dummy_protocol_init(&protocol, NULL, 1000u);
    dummy_protocol_enable_static_fallback(&protocol);
    rc = dry_run_packet(&protocol, DUMMY_ENDPOINT_RGB_ENABLE_ARGUMENT,
                        &enabled, sizeof(enabled));
    if (rc != DUMMY_OK) return rc;
    rc = dry_run_packet(&protocol, DUMMY_ENDPOINT_RGB_ENABLE_TRIGGER,
                        NULL, 0u);
    if (rc != DUMMY_OK) return rc;
    for (uint32_t value = 0u; value <= 2u; ++value) {
        dummy_put_u32_le(mode, value);
        rc = dry_run_packet(&protocol, DUMMY_ENDPOINT_RGB_MODE_ARGUMENT,
                            mode, sizeof(mode));
        if (rc != DUMMY_OK) return rc;
        rc = dry_run_packet(&protocol, DUMMY_ENDPOINT_RGB_MODE_TRIGGER,
                            NULL, 0u);
        if (rc != DUMMY_OK) return rc;
    }
    return DUMMY_OK;
}

static int run_hardware_test(int allow_static_fallback)
{
    dummy_transport_t transport = {0};
    dummy_protocol_t protocol;
    dummy_robot_t robot;
    char *json = NULL;
    size_t json_length = 0u;
    int rc;

    rc = dummy_backend_reconnect(&transport, 3u, 1000u);
    if (rc != DUMMY_OK) {
        fprintf(stderr, "[ERROR] %s\n", dummy_status_string(rc));
        return rc;
    }
    dummy_protocol_init(&protocol, &transport, 1500u);
    rc = dummy_protocol_read_and_verify_descriptor(&protocol, &json,
                                                   &json_length);
    if (rc != DUMMY_OK && allow_static_fallback) {
        fprintf(stderr, "[ERROR] descriptor verification failed: %s\n",
                dummy_status_string(rc));
        rc = dummy_protocol_enable_static_fallback(&protocol);
    }
    if (rc != DUMMY_OK) {
        fprintf(stderr, "[ERROR] %s\n", dummy_status_string(rc));
        dummy_transport_close(&transport);
        return rc;
    }
    free(json);
    dummy_robot_init(&robot, &protocol);

    rc = dummy_robot_rgb_enable(&robot, true);
    if (rc != DUMMY_OK) goto done;
    sleep_ms(1000u);
    for (uint32_t mode = 0u; mode <= 2u; ++mode) {
        rc = dummy_robot_rgb_mode(&robot, mode);
        if (rc != DUMMY_OK) goto done;
        sleep_ms(1500u);
    }
    for (unsigned i = 0; i < 10u; ++i) {
        rc = dummy_robot_rgb_mode(&robot, (i & 1u) ? 1u : 2u);
        if (rc != DUMMY_OK) goto done;
        sleep_ms(500u);
    }
    printf("[RGB] 10-switch stability test complete\n");

done:
    if (rc == DUMMY_ERR_DISCONNECTED) {
        fprintf(stderr, "[ERROR] Dummy disconnected\n");
    } else if (rc != DUMMY_OK) {
        fprintf(stderr, "[ERROR] %s\n", dummy_status_string(rc));
    }
    dummy_transport_close(&transport);
    return rc;
}

static void print_usage(const char *program)
{
    printf("Usage:\n");
    printf("  %s                         # dry-run only\n", program);
    printf("  %s %s %s\n", program, EXECUTE_OPTION, EXECUTE_TOKEN);
    printf("  Add --static-crc-fallback only for an explicitly approved "
           "diagnostic run.\n");
}

int main(int argc, char **argv)
{
    int allow_static_fallback = 0;
    int rc;
    if (argc == 1) {
        rc = run_dry_mode();
        return rc == DUMMY_OK ? EXIT_SUCCESS : EXIT_FAILURE;
    }
    if (argc < 3 || strcmp(argv[1], EXECUTE_OPTION) != 0 ||
        strcmp(argv[2], EXECUTE_TOKEN) != 0) {
        print_usage(argv[0]);
        return EXIT_FAILURE;
    }
    for (int i = 3; i < argc; ++i) {
        if (strcmp(argv[i], "--static-crc-fallback") == 0) {
            allow_static_fallback = 1;
        } else {
            print_usage(argv[0]);
            return EXIT_FAILURE;
        }
    }
    rc = run_hardware_test(allow_static_fallback);
    return rc == DUMMY_OK ? EXIT_SUCCESS : EXIT_FAILURE;
}
