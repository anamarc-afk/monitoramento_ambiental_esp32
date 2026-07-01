#ifndef MQTT_H
#define MQTT_H

void mqtt_start(void);
void mqtt_publish(const char *topic, const char *msg);
void mqtt_subscribe(const char *topic);

#endif