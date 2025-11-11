#ifndef WIFI_H
#define WIFI_H

#include <zephyr/kernel.h>

/* Wi-Fi Credentials */
#define WIFI_SSID   "BHAVIK"
#define WIFI_PSK    "kingbhavik1008"

/* TCP Server Configuration */
#define SERVER_IP   "192.168.0.104"   // Replace with your PC/server IP
#define SERVER_PORT 8000

int wifi_setup(void);
int tcp_send_data(const char *data);

#endif // WIFI_H
