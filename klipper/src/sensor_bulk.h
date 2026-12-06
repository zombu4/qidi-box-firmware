#ifndef __SENSOR_BULK_H
#define __SENSOR_BULK_H

// Buffer of measurements waiting to be sent. sequence: number of the next
// report. possible_overflows: count kept for the status report. data_count:
// bytes used in data. data: up to 51 bytes of measurement data.
struct sensor_bulk {
    uint16_t sequence, possible_overflows;
    uint8_t data_count;
    uint8_t data[51];
};

// Functions implemented in sensor_bulk.c.
void sensor_bulk_reset(struct sensor_bulk *sb);
void sensor_bulk_report(struct sensor_bulk *sb, uint8_t oid);
void sensor_bulk_status(struct sensor_bulk *sb, uint8_t oid
                        , uint32_t time1, uint32_t query_ticks, uint32_t fifo);

#endif // sensor_bulk.h
