#ifndef __UPLINK_H
#define __UPLINK_H

#include <stdint.h>

/*
 * 预留的 4G / MQTT 上报打包接口，本版不含传输实现。
 * 主题与字段名按方案设计第 9 节给出，正式接入时需与上位机协议逐字段核对。
 */
typedef enum {
    UPLINK_EVT_HEARTBEAT = 0,   /* ebike/{id}/hb    */
    UPLINK_EVT_LOCATION,        /* ebike/{id}/loc   */
    UPLINK_EVT_ALARM,           /* ebike/{id}/alarm */
    UPLINK_EVT_STATE,           /* ebike/{id}/state */
    UPLINK_EVT_ACK              /* ebike/{id}/ack   */
} uplink_event_t;

/* 生成主题，返回写入长度 */
int      Uplink_Topic(char *buf, uint16_t size, const char *id, uplink_event_t evt);

/* 各报文的 JSON 载荷，返回写入长度 */
int      Uplink_PackHeartbeat(char *buf, uint16_t size, uint8_t bat, const char *stat, int8_t csq, const char *ver);
int      Uplink_PackLocation(char *buf, uint16_t size, int32_t lat_e7, int32_t lon_e7, float acc, float spd, float hdg, uint8_t conf);
int      Uplink_PackAlarm(char *buf, uint16_t size, const char *type, const char *feat, uint32_t seq, uint32_t ts);
int      Uplink_PackState(char *buf, uint16_t size, const char *stat, uint8_t arm, uint8_t bat, uint8_t fence, const char *ver);
int      Uplink_PackAck(char *buf, uint16_t size, const char *cmd_id, int32_t code);

#endif
