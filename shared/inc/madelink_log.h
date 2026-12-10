#ifndef MADELINK_LOG_H
#define MADELINK_LOG_H

#include <stdio.h>

#define MDL_LOG_LEVEL_ERROR 0
#define MDL_LOG_LEVEL_WARN  1
#define MDL_LOG_LEVEL_INFO  2
#define MDL_LOG_LEVEL_DEBUG 3

#ifndef MDL_LOG_LEVEL
#define MDL_LOG_LEVEL MDL_LOG_LEVEL_DEBUG
#endif

#if MDL_LOG_LEVEL < MDL_LOG_LEVEL_ERROR || MDL_LOG_LEVEL > MDL_LOG_LEVEL_DEBUG
#error "MDL_LOG_LEVEL must be between 0 (error) and 3 (debug)"
#endif

#ifndef MDL_LOGE
#if MDL_LOG_LEVEL >= MDL_LOG_LEVEL_ERROR
#define MDL_LOGE(tag, format, ...) printf("E: [%s]: " format "\n", tag, ##__VA_ARGS__)
#else
#define MDL_LOGE(...) ((void)0)
#endif
#endif

#ifndef MDL_LOGW
#if MDL_LOG_LEVEL >= MDL_LOG_LEVEL_WARN
#define MDL_LOGW(tag, format, ...) printf("W: [%s]: " format "\n", tag, ##__VA_ARGS__)
#else
#define MDL_LOGW(...) ((void)0)
#endif
#endif

#ifndef MDL_LOGI
#if MDL_LOG_LEVEL >= MDL_LOG_LEVEL_INFO
#define MDL_LOGI(tag, format, ...) printf("I: [%s]: " format "\n", tag, ##__VA_ARGS__)
#else
#define MDL_LOGI(...) ((void)0)
#endif
#endif

#ifndef MDL_LOGD
#if MDL_LOG_LEVEL >= MDL_LOG_LEVEL_DEBUG
#define MDL_LOGD(tag, format, ...) printf("D: [%s]: " format "\n", tag, ##__VA_ARGS__)
#else
#define MDL_LOGD(...) ((void)0)
#endif
#endif

#endif
