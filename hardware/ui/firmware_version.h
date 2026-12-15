#pragma once
#include <stdio.h>

static inline const char* fw_version_build_string(void) {
    static char buf[8];
    int year, day;
    char mon[4];
    int hour, min, sec;
    sscanf(__DATE__, "%s %d %d", mon, &day, &year);
    sscanf(__TIME__, "%d:%d:%d", &hour, &min, &sec);
    snprintf(buf, sizeof(buf), "%02d%02d%02d", day, hour, min);
    return buf;
}

#define FW_VERSION  "77"


