#include "wifi.h"
#include <zephyr/net/net_if.h>
#include <zephyr/net/socket.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/logging/log.h>
#include <string.h>
#include <errno.h>

LOG_MODULE_DECLARE(main);

static int sock = -1;

/* --------------------------------
 * Wi-Fi setup (connect to SSID)
 * -------------------------------- */
int wifi_setup(void)
{
    struct net_if *iface = net_if_get_default();
    struct wifi_connect_req_params cnx = {0};

    cnx.ssid = (uint8_t *)WIFI_SSID;
    cnx.ssid_length = strlen(WIFI_SSID);
    cnx.psk = (uint8_t *)WIFI_PSK;
    cnx.psk_length = strlen(WIFI_PSK);
    cnx.security = WIFI_SECURITY_TYPE_PSK;
    cnx.channel = 0;
    cnx.timeout = SYS_FOREVER_MS;

    LOG_INF("Connecting to Wi-Fi SSID: %s", WIFI_SSID);

    if (net_mgmt(NET_REQUEST_WIFI_CONNECT, iface, &cnx, sizeof(cnx))) {
        LOG_ERR("Wi-Fi connection failed!");
        return -1;
    }

    LOG_INF("Wi-Fi connected successfully.");
    return 0;
}

/* --------------------------------
 * TCP sender: send biomedical data
 * -------------------------------- */
int tcp_send_data(const char *data)
{
    struct sockaddr_in server_addr;
    int ret;

    sock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (sock < 0) {
        LOG_ERR("Socket creation failed: %d", errno);
        return -1;
    }

    memset(&server_addr, 0, sizeof(server_addr));
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(SERVER_PORT);

    ret = net_addr_pton(AF_INET, SERVER_IP, &server_addr.sin_addr);
    if (ret < 0) {
        LOG_ERR("Invalid IP address format");
        close(sock);
        return -1;
    }

    ret = connect(sock, (struct sockaddr *)&server_addr, sizeof(server_addr));
    if (ret < 0) {
        LOG_ERR("TCP connection failed: %d", errno);
        close(sock);
        return -1;
    }

    ret = send(sock, data, strlen(data), 0);
    if (ret < 0) {
        LOG_ERR("Send failed: %d", errno);
        close(sock);
        return -1;
    }

    close(sock);
    return 0;
}
