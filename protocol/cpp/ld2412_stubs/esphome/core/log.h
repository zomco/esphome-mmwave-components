#pragma once
#include <cstdio>
#define ESP_LOGCONFIG(tag, fmt, ...) do { (void) (tag); std::printf(fmt "\n", ##__VA_ARGS__); } while (0)
#define ESP_LOGI(tag, fmt, ...) do { (void) (tag); std::printf(fmt "\n", ##__VA_ARGS__); } while (0)
#define ESP_LOGW(tag, fmt, ...) do { (void) (tag); std::printf(fmt "\n", ##__VA_ARGS__); } while (0)
#define LOG_BINARY_SENSOR(prefix, name, obj) ((void) (obj))
#define LOG_SENSOR(prefix, name, obj) ((void) (obj))
