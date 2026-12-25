// What src/radio/client.c uses of ar_libre's library (lib/arlink.h there), for
// the host tests: tests/wiring/send.c is the library.
#pragma once
#include <stdint.h>

typedef struct bb_host_t bb_host_t;
typedef struct bb_dev_t bb_dev_t;
typedef struct bb_dev_t *bb_dev_list_t;
typedef struct bb_dev_handle_t bb_dev_handle_t;
typedef struct bb_sock_opt_t { uint32_t tx_buf_size, rx_buf_size; } bb_sock_opt_t;
int bb_host_connect(bb_host_t **phost, const char *addr, int port);
int bb_dev_getlist(bb_host_t *phost, bb_dev_list_t **plist);
int bb_dev_freelist(bb_dev_list_t *plist);
bb_dev_handle_t *bb_dev_open(bb_dev_t *dev);
int bb_socket_open(bb_dev_handle_t *dev, int slot, uint32_t port, uint32_t flag, bb_sock_opt_t *opt);
int bb_socket_read(int sockfd, void *buf, uint32_t len, int timeout_ms);
int bb_socket_write(int sockfd, const void *buf, uint32_t len, int timeout_ms);
int bb_socket_close(int sockfd);
const char *arlink_version(void);
int arlink_socket_write_all(int sockfd, const void *buf, uint32_t len, int timeout_ms);
typedef void (*arlink_write_cb)(int sockfd, uint32_t len, int32_t taken, uint64_t ns, void *user);
int arlink_socket_on_write(int sockfd, arlink_write_cb cb, void *user);
int arlink_request(uint32_t request_code, const void *in, uint32_t inlen, void *out,
                   uint32_t outcap, uint32_t *got, int timeout_ms);
typedef void (*arlink_event_cb)(const uint8_t *data, uint32_t len, void *user);
int arlink_subscribe(int event, arlink_event_cb cb, void *user);
