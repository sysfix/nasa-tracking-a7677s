/**
 * @file aiot_state_api.h
 * @brief SDK Core status-code header. All Core API return values are listed here
 * @date 2019-12-27
 *
 * @copyright Copyright (C) 2015-2018 Alibaba Group Holding Limited
 *
 */

#ifndef _AIOT_STATE_API_H_
#define _AIOT_STATE_API_H_

#if defined(__cplusplus)
extern "C" {
#endif

#include <stdint.h>
#include "core_stdinc.h"

/**
 * @brief Prototype of the SDK log-output callback
 */
typedef int32_t (* aiot_state_logcb_t)(int32_t code, char *message);

/**
 * @brief Set the callback used for SDK log output
 *
 * @param handler Log callback function
 *
 * @return int32_t Reserved
 */
int32_t aiot_state_set_logcb(aiot_state_logcb_t handler);

/**
 * @brief API executed successfully
 *
 */
#define STATE_SUCCESS                                               (0x0000)

/**
 * @brief -0x0100~-0x01FF: status codes returned when the SDK checks user input parameters
 *
 */
#define STATE_USER_INPUT_BASE                                       (-0x0100)

/**
 * @brief User input contains an invalid null pointer
 *
 */
#define STATE_USER_INPUT_NULL_POINTER                               (-0x0101)

/**
 * @brief User input contains an out-of-range value
 *
 */
#define STATE_USER_INPUT_OUT_RANGE                                  (-0x0102)

/**
 * @brief The configuration option supplied by the user is not understood by the SDK module
 *
 */
#define STATE_USER_INPUT_UNKNOWN_OPTION                             (-0x0103)

/**
 * @brief User input is missing productKey
 *
 */
#define STATE_USER_INPUT_MISSING_PRODUCT_KEY                        (-0x0104)

/**
 * @brief User input is missing deviceName
 *
 */
#define STATE_USER_INPUT_MISSING_DEVICE_NAME                        (-0x0105)

/**
 * @brief User input is missing deviceSecret
 *
 */
#define STATE_USER_INPUT_MISSING_DEVICE_SECRET                      (-0x0106)

/**
 * @brief User input is missing productSecret
 *
 */
#define STATE_USER_INPUT_MISSING_PRODUCT_SECRET                     (-0x0107)

/**
 * @brief User input is missing a domain name or IP address
 *
 */
#define STATE_USER_INPUT_MISSING_HOST                               (-0x0108)

/**
 * @brief The user has already destroyed the instance (for example with @ref aiot_mqtt_deinit); remaining APIs that operate on this instance must not be called
 *
 */
#define STATE_USER_INPUT_EXEC_DISABLED                              (-0x0109)

/**
 * @brief Failed to parse the JSON string supplied by the user
 *
 */
#define STATE_USER_INPUT_JSON_PARSE_FAILED                          (-0x010A)

/**
 * @brief -0x0200~-0x02FF: status codes returned when the SDK calls system-dependency functions
 *
 */
#define STATE_SYS_DEPEND_BASE                                       (-0x0200)

/**
 * @brief @ref aiot_sysdep_portfile_t::core_sysdep_malloc failed to allocate memory
 *
 */
#define STATE_SYS_DEPEND_MALLOC_FAILED                              (-0x0201)

/**
 * @brief An input argument other than cred to @ref aiot_sysdep_portfile_t::core_sysdep_network_setopt is invalid
 *
 */
#define STATE_SYS_DEPEND_NWK_INVALID_OPTION                         (-0x0202)

/**
 * @brief @ref aiot_sysdep_portfile_t::core_sysdep_network_establish failed to establish the network
 *
 */
#define STATE_SYS_DEPEND_NWK_EST_FAILED                             (-0x0203)

/**
 * @brief The SDK detected that the network is disconnected
 *
 */
#define STATE_SYS_DEPEND_NWK_CLOSED                                 (-0x0204)

/**
 * @brief The SDK actually read less data from the network than expected
 *
 */
#define STATE_SYS_DEPEND_NWK_READ_LESSDATA                          (-0x0205)

/**
 * @brief The SDK actually wrote less data to the network than expected
 *
 */
#define STATE_SYS_DEPEND_NWK_WRITE_LESSDATA                         (-0x0206)

/**
 * @brief @ref aiot_sysdep_portfile_t::core_sysdep_network_recv returned due to timeout
 *
 */
#define STATE_SYS_DEPEND_NWK_READ_OVERTIME                          (-0x0207)

/**
 * @brief The cred input argument to @ref aiot_sysdep_portfile_t::core_sysdep_network_setopt is invalid
 *
 */
#define STATE_SYS_DEPEND_NWK_INVALID_CRED                           (-0x0208)

/**
 * @brief @ref aiot_sysdep_portfile_t::core_sysdep_network_send encountered an error while sending data
 *
 */
#define STATE_SYS_DEPEND_NWK_SEND_ERR                               (-0x0209)

/**
 * @brief @ref aiot_sysdep_portfile_t::core_sysdep_network_recv encountered an error while receiving data
 *
 */
#define STATE_SYS_DEPEND_NWK_RECV_ERR                               (-0x020A)

/**
 * @brief -0x0300~-0x03FF: status codes inside the SDK MQTT module
 *
 */
#define STATE_MQTT_BASE                                             (-0x0300)

/**
 * @brief When MQTT tried to connect, the CONNACK packet returned by the server had an invalid format
 *
 */
#define STATE_MQTT_CONNACK_FMT_ERROR                                (-0x0301)

/**
 * @brief During MQTT connect, the server reported that the MQTT protocol version used by this client is not supported
 *
 */
#define STATE_MQTT_CONNACK_RCODE_UNACCEPTABLE_PROTOCOL_VERSION      (-0x0302)

/**
 * @brief During MQTT connect, the server reported that the service is unavailable; clientId may be incorrect or the keep-alive interval may be unreasonable
 *
 */
#define STATE_MQTT_CONNACK_RCODE_SERVER_UNAVAILABLE                 (-0x0303)

/**
 * @brief During MQTT connect, the server returned that the username or password is invalid
 *
 */
#define STATE_MQTT_CONNACK_RCODE_BAD_USERNAME_PASSWORD              (-0x0304)

/**
 * @brief During MQTT connect, the server returned authentication failure; the username or password is wrong, usually because the device triplet is incorrect
 *
 */
#define STATE_MQTT_CONNACK_RCODE_NOT_AUTHORIZED                     (-0x0305)

/**
 * @brief During MQTT connect, the server returned an unknown CONNACK packet
 *
 */
#define STATE_MQTT_CONNACK_RCODE_UNKNOWN                            (-0x0306)

/**
 * @brief While caching a QoS1 MQTT message, packetId wraparound was detected
 *
 */
#define STATE_MQTT_PUBLIST_PACKET_ID_ROLL                           (-0x0307)

/**
 * @brief During MQTT publish or subscribe, the Topic format does not meet the protocol specification
 *
 */
#define STATE_MQTT_TOPIC_INVALID                                    (-0x0308)

/**
 * @brief Status code used by the SDK to report Topic content during MQTT publish, subscribe, or unsubscribe
 *
 */
#define STATE_MQTT_LOG_TOPIC                                        (-0x0309)

/**
 * @brief Status code used by the SDK to report MQTT message content during send or receive
 *
 */
#define STATE_MQTT_LOG_HEXDUMP                                      (-0x030A)

/**
 * @brief MQTT connection established successfully
 *
 */
#define STATE_MQTT_CONNECT_SUCCESS                                  (-0x030B)

/**
 * @brief The MQTT packet read by the SDK contains a remaining-length field that does not meet the protocol specification
 *
 */
#define STATE_MQTT_MALFORMED_REMAINING_LEN                          (-0x030C)

/**
 * @brief The MQTT packet read by the SDK does not match the byte count parsed according to the protocol specification
 *
 */
#define STATE_MQTT_MALFORMED_REMAINING_BYTES                        (-0x030D)

/**
 * @brief The SDK read an MQTT packet type that is not yet supported
 *
 */
#define STATE_MQTT_PACKET_TYPE_UNKNOWN                              (-0x030E)

/**
 * @brief During MQTT subscribe or unsubscribe, the server returned an operation-failure response
 *
 */
#define STATE_MQTT_SUBACK_RCODE_FAILURE                             (-0x030F)

/**
 * @brief During MQTT subscribe or unsubscribe, the server returned a response that could not be parsed
 *
 */
#define STATE_MQTT_SUBACK_RCODE_UNKNOWN                             (-0x0310)

/**
 * @brief When receiving an MQTT message, the Topic in the message failed to match the list of understood Topics
 *
 */
#define STATE_MQTT_TOPIC_COMPARE_FAILED                             (-0x0311)

/**
 * @brief While executing @ref aiot_mqtt_deinit, waiting for other APIs to finish exceeded the configured timeout, so MQTT instance destruction failed
 *
 */
#define STATE_MQTT_DEINIT_TIMEOUT                                   (-0x0312)

/**
 * @brief Log status code related to an MQTT-initiated connection to the server
 *
 */
#define STATE_MQTT_LOG_CONNECT                                      (-0x0313)

/**
 * @brief Log status code related to automatic MQTT reconnection after disconnect
 *
 */
#define STATE_MQTT_LOG_RECONNECTING                                 (-0x0314)

/**
 * @brief Log status code related to MQTT connection timeout
 *
 */
#define STATE_MQTT_LOG_CONNECT_TIMEOUT                              (-0x0315)

/**
 * @brief Log status code related to an MQTT-initiated disconnect from the server
 *
 */
#define STATE_MQTT_LOG_DISCONNECT                                   (-0x0316)

/**
 * @brief Log status code related to the username used when MQTT connects to the server
 *
 */
#define STATE_MQTT_LOG_USERNAME                                     (-0x0317)

/**
 * @brief Log status code related to the password used when MQTT connects to the server
 *
 */
#define STATE_MQTT_LOG_PASSWORD                                     (-0x0318)

/**
 * @brief Log status code related to the clientId used when MQTT connects to the server
 *
 */
#define STATE_MQTT_LOG_CLIENTID                                     (-0x0319)

/**
 * @brief Log status code related to the PSK-TLS key used when MQTT connects to the server
 *
 */
#define STATE_MQTT_LOG_TLS_PSK                                      (-0x031A)

/**
 * @brief During MQTT publish, subscribe, or unsubscribe, the Topic length exceeds the IoT platform limit; execution is aborted
 *
 */
#define STATE_MQTT_TOPIC_TOO_LONG                                   (-0x031B)

/**
 * @brief During MQTT publish, the Payload length exceeds the IoT platform limit; execution is aborted
 *
 */
#define STATE_MQTT_PUB_PAYLOAD_TOO_LONG                             (-0x031C)

/**
 * @brief Backup IP address used when MQTT connects to the server
 *
 */
#define STATE_MQTT_LOG_BACKUP_IP                                    (-0x031D)

/**
 * @brief Received an invalid MQTT PINRESP packet
 * 
 */
#define STATE_MQTT_RECV_INVALID_PINRESP_PACKET                      (-0x031E)

/**
 * @brief Received an invalid MQTT PUBLISH packet
 * 
 */
#define STATE_MQTT_RECV_INVALID_PUBLISH_PACKET                      (-0x031F)

/**
 * @brief Received an invalid MQTT PUBACK packet
 * 
 */
#define STATE_MQTT_RECV_INVALID_PUBACK_PACKET                       (-0x0320)

/**
 * @brief -0x0400~-0x04FF: status codes inside the SDK HTTP module
 *
 */
#define STATE_HTTP_BASE                                             (-0x0400)

/**
 * @brief While parsing a received HTTP packet, a valid status line could not be obtained, so HTTP StatusCode is unavailable
 *
 */
#define STATE_HTTP_STATUS_LINE_INVALID                              (-0x0401)

/**
 * @brief While parsing a received HTTP packet, the body has been fully received and there is no more data
 *
 */
#define STATE_HTTP_READ_BODY_FINISHED                               (-0x0402)

/**
 * @brief While executing @ref aiot_http_deinit, waiting for other APIs to finish exceeded the configured timeout, so HTTP instance destruction failed
 *
 */
#define STATE_HTTP_DEINIT_TIMEOUT                                   (-0x0403)

/**
 * @brief Authentication failed because the HTTP authentication response StatusCode is not 200
 *
 */
#define STATE_HTTP_AUTH_CODE_FAILED                                 (-0x0404)

/**
 * @brief Authentication failed because reception of the HTTP authentication response is incomplete
 *
 */
#define STATE_HTTP_AUTH_NOT_FINISHED                                (-0x0405)

/**
 * @brief Authentication failed because a Token could not be parsed from the HTTP authentication response
 *
 */
#define STATE_HTTP_AUTH_TOKEN_FAILED                                (-0x0406)

/**
 * @brief The device is not yet authenticated; call @ref aiot_http_auth first to authenticate the device
 *
 */
#define STATE_HTTP_NEED_AUTH                                        (-0x0407)

/**
 * @brief Reception of HTTP response data is incomplete; check whether the network is abnormal
 *
 */
#define STATE_HTTP_RECV_NOT_FINISHED                                (-0x0408)

/**
 * @brief The internal buffer is too short; call @ref aiot_http_setopt to set @ref AIOT_HTTPOPT_HEADER_BUFFER_LEN and increase the buffer length
 *
 */
#define STATE_HTTP_HEADER_BUFFER_TOO_SHORT                          (-0x0409)

/**
 * @brief HTTP header reception error
 *
 */
#define STATE_HTTP_HEADER_INVALID                                   (-0x040A)

/**
 * @brief Status code used for logs related to sending HTTP headers
 *
 */
#define STATE_HTTP_LOG_SEND_HEADER                                  (-0x040B)

/**
 * @brief Status code used for logs related to sending HTTP content
 *
 */
#define STATE_HTTP_LOG_SEND_CONTENT                                 (-0x040C)

/**
 * @brief Status code used for logs related to receiving HTTP headers
 *
 */
#define STATE_HTTP_LOG_RECV_HEADER                                  (-0x040D)

/**
 * @brief Status code used for logs related to receiving HTTP content
 *
 */
#define STATE_HTTP_LOG_RECV_CONTENT                                 (-0x040E)

/**
 * @brief Status code used for logs related to HTTP connection disconnect
 *
 */
#define STATE_HTTP_LOG_DISCONNECT                                   (-0x040F)

/**
 * @brief Status code used for logs related to HTTP authentication exchange
 *
 */
#define STATE_HTTP_LOG_AUTH                                         (-0x0410)

/**
 * @brief Authentication failed because the HTTP response content is not as expected
 *
 */
#define STATE_HTTP_AUTH_NOT_EXPECTED                                (-0x0411)

/**
 * @brief The HTTP packet payload is empty and reception is complete
 *
 */
#define STATE_HTTP_READ_BODY_EMPTY                                  (-0x0412)

/**
 * @brief -0x0F00~-0x0FFF: status codes inside the SDK low-level system-dependency module
 *
 */
#define STATE_PORT_BASE                                             (-0x0F00)

/**
 * @brief A low-level dependency function received an invalid null-pointer argument and failed
 *
 */
#define STATE_PORT_INPUT_NULL_POINTER                               (-0x0F01)

/**
 * @brief A low-level dependency function received an input argument outside the valid range and failed
 *
 */
#define STATE_PORT_INPUT_OUT_RANGE                                  (-0x0F02)

/**
 * @brief A low-level dependency function encountered a memory-allocation error and failed
 *
 */
#define STATE_PORT_MALLOC_FAILED                                    (-0x0F03)

/**
 * @brief A low-level dependency function found a missing domain name or IP address and failed
 *
 */
#define STATE_PORT_MISSING_HOST                                     (-0x0F04)

/**
 * @brief A low-level dependency function found that TCP client establishment is not implemented and failed
 *
 */
#define STATE_PORT_TCP_CLIENT_NOT_IMPLEMENT                         (-0x0F05)

/**
 * @brief A low-level dependency function found that TCP server establishment is not implemented and failed
 *
 */
#define STATE_PORT_TCP_SERVER_NOT_IMPLEMENT                         (-0x0F06)

/**
 * @brief A low-level dependency function found that UDP client establishment is not implemented and failed
 *
 */
#define STATE_PORT_UDP_CLIENT_NOT_IMPLEMENT                         (-0x0F07)

/**
 * @brief A low-level dependency function found that UDP server establishment is not implemented and failed
 *
 */
#define STATE_PORT_UDP_SERVER_NOT_IMPLEMENT                         (-0x0F08)

/**
 * @brief A low-level dependency function received an unknown network-layer option and failed
 *
 */
#define STATE_PORT_NETWORK_UNKNOWN_OPTION                           (-0x0F09)

/**
 * @brief A low-level dependency function received an unknown socket type and failed
 *
 */
#define STATE_PORT_NETWORK_UNKNOWN_SOCKET_TYPE                      (-0x0F0A)

/**
 * @brief A low-level dependency function encountered a DNS resolution error and failed
 *
 */
#define STATE_PORT_NETWORK_DNS_FAILED                               (-0x0F0B)

/**
 * @brief A low-level dependency function encountered a socket-creation error while establishing a network connection and failed
 *
 */
#define STATE_PORT_NETWORK_SOCKET_CREATE_FAILED                     (-0x0F0C)

/**
 * @brief A low-level dependency function encountered a socket-configuration error while establishing a network connection and failed
 *
 */
#define STATE_PORT_NETWORK_SOCKET_CONFIG_FAILED                     (-0x0F0D)

/**
 * @brief A low-level dependency function encountered a bind error while establishing a network connection and failed
 *
 */
#define STATE_PORT_NETWORK_SOCKET_BIND_FAILED                       (-0x0F0E)

/**
 * @brief A low-level dependency function timed out before the TCP connection succeeded and failed
 *
 */
#define STATE_PORT_NETWORK_CONNECT_TIMEOUT                          (-0x0F0F)

/**
 * @brief A low-level dependency function encountered a TCP connection-establishment error and failed
 *
 */
#define STATE_PORT_NETWORK_CONNECT_FAILED                           (-0x0F10)

/**
 * @brief A low-level dependency function encountered a socket select error and failed
 *
 */
#define STATE_PORT_NETWORK_SELECT_FAILED                            (-0x0F11)

/**
 * @brief A low-level dependency function encountered a network-layer send error and failed
 *
 */
#define STATE_PORT_NETWORK_SEND_FAILED                              (-0x0F12)

/**
 * @brief A low-level dependency function encountered a network-layer receive error and failed
 *
 */
#define STATE_PORT_NETWORK_RECV_FAILED                              (-0x0F13)

/**
 * @brief A low-level dependency function found the connection already closed while sending data and failed
 *
 */
#define STATE_PORT_NETWORK_SEND_CONNECTION_CLOSED                   (-0x0F14)

/**
 * @brief A low-level dependency function found the connection already closed while receiving data and failed
 *
 */
#define STATE_PORT_NETWORK_RECV_CONNECTION_CLOSED                   (-0x0F15)

/**
 * @brief A low-level dependency function received an unknown security-credential option and failed
 *
 */
#define STATE_PORT_TLS_INVALID_CRED_OPTION                          (-0x0F16)

/**
 * @brief A low-level dependency function received an invalid maximum TLS fragment length and failed
 *
 */
#define STATE_PORT_TLS_INVALID_MAX_FRAGMENT                         (-0x0F17)

/**
 * @brief A low-level dependency function received an invalid server certificate and failed
 *
 */
#define STATE_PORT_TLS_INVALID_SERVER_CERT                          (-0x0F18)

/**
 * @brief A low-level dependency function received an invalid client certificate and failed
 *
 */
#define STATE_PORT_TLS_INVALID_CLIENT_CERT                          (-0x0F19)

/**
 * @brief A low-level dependency function received an invalid client key and failed
 *
 */
#define STATE_PORT_TLS_INVALID_CLIENT_KEY                           (-0x0F1A)

/**
 * @brief A low-level dependency function encountered a socket-creation error while establishing a TLS connection and failed
 *
 */
#define STATE_PORT_TLS_SOCKET_CREATE_FAILED                         (-0x0F1B)

/**
 * @brief A low-level dependency function encountered a socket-connect error while establishing a TLS connection and failed
 *
 */
#define STATE_PORT_TLS_SOCKET_CONNECT_FAILED                        (-0x0F1C)

/**
 * @brief A low-level dependency function encountered a handshake failure while establishing a TLS connection and failed
 *
 */
#define STATE_PORT_TLS_INVALID_RECORD                               (-0x0F1D)

/**
 * @brief A low-level dependency function encountered a receive error on a TLS connection and failed
 *
 */
#define STATE_PORT_TLS_RECV_FAILED                                  (-0x0F1E)

/**
 * @brief A low-level dependency function encountered a send error on a TLS connection and failed
 *
 */
#define STATE_PORT_TLS_SEND_FAILED                                  (-0x0F1F)

/**
 * @brief A low-level dependency function found the TLS connection already closed while receiving data and failed
 *
 */
#define STATE_PORT_TLS_RECV_CONNECTION_CLOSED                       (-0x0F20)

/**
 * @brief A low-level dependency function found the TLS connection already closed while sending data and failed
 *
 */
#define STATE_PORT_TLS_SEND_CONNECTION_CLOSED                       (-0x0F21)

/**
 * @brief A low-level dependency function encountered a PSK configuration error while establishing a TLS connection and failed
 *
 */
#define STATE_PORT_TLS_CONFIG_PSK_FAILED                            (-0x0F22)

/**
 * @brief A low-level dependency function encountered a handshake error other than an invalid record while establishing a TLS connection and failed
 *
 */
#define STATE_PORT_TLS_INVALID_HANDSHAKE                            (-0x0F23)

/**
 * @brief Setting the PSK configuration during DTLS handshake failed
 *
 */
#define STATE_PORT_DTLS_CONFIG_PSK_FAILED                           (-0x0F24)

/**
 * @brief DTLS handshake failed
 *
 */
#define STATE_PORT_DTLS_HANDSHAKE_FAILED                            (-0x0F25)

/**
 * @brief DTLS connection establishment failed
 *
 */
#define STATE_PORT_NETWORK_DTLS_CONNECT_FAILED                      (-0x0F26)

/**
 * @brief A previous DTLS handshake is still in progress
 *
 */
#define STATE_PORT_DTLS_HANDSHAKE_IN_PROGRESS                       (-0x0F27)


#if defined(__cplusplus)
}
#endif

#endif /* #ifndef _AIOT_STATE_API_H_ */

