#include <stdint.h>
#include "debug.h"
#include "uplink.h"

static const char *const topic_suffix[] = { "hb", "loc", "alarm", "state", "ack" };

int Uplink_Topic(char *buf, uint16_t size, const char *id, uplink_event_t evt)
{
    if ((int)evt < 0 || evt > UPLINK_EVT_ACK) {
        return Debug_Sprintf(buf, size, "");
    }
    return Debug_Sprintf(buf, size, "ebike/%s/%s", id, topic_suffix[evt]);
}

int Uplink_PackHeartbeat(char *buf, uint16_t size, uint8_t bat, const char *stat, int8_t csq, const char *ver)
{
    return Debug_Sprintf(buf, size, "{\"bat\":%d,\"stat\":\"%s\",\"csq\":%d,\"ver\":\"%s\"}",
                        bat, stat, csq, ver);
}

int Uplink_PackLocation(char *buf, uint16_t size, int32_t lat_e7, int32_t lon_e7,
                        float acc, float spd, float hdg, uint8_t conf)
{
    return Debug_Sprintf(buf, size, "{\"lat\":%.6f,\"lon\":%.6f,\"acc\":%.1f,\"spd\":%.2f,\"hdg\":%.1f,\"src\":\"G\",\"conf\":%d}",
                        (double)lat_e7 / 1e7, (double)lon_e7 / 1e7, acc, spd, hdg, conf);
}

int Uplink_PackAlarm(char *buf, uint16_t size, const char *type, const char *feat, uint32_t seq, uint32_t ts)
{
    return Debug_Sprintf(buf, size, "{\"type\":\"%s\",\"feat\":\"%s\",\"seq\":%lu,\"ts\":%lu}",
                        type, feat, seq, ts);
}

int Uplink_PackState(char *buf, uint16_t size, const char *stat, uint8_t arm, uint8_t bat, uint8_t fence, const char *ver)
{
    return Debug_Sprintf(buf, size, "{\"stat\":\"%s\",\"arm\":%d,\"bat\":%d,\"fence\":%d,\"ver\":\"%s\"}",
                        stat, arm, bat, fence, ver);
}

int Uplink_PackAck(char *buf, uint16_t size, const char *cmd_id, int32_t code)
{
    return Debug_Sprintf(buf, size, "{\"cmdId\":\"%s\",\"code\":%d}", cmd_id, code);
}
