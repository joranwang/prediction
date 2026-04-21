// Copyright 2022, TK Inc. All rights reserved

#ifndef TK_PREDICTION_LOG_H_
#define TK_PREDICTION_LOG_H_

#ifdef ENABLE_JIAN
#include <jian/jian.h>
#define TK_LOG_DEBUG JLOGGER_DEBUG_S("prediction_log")
#define TK_LOG_INFO JLOGGER_INFO_S("prediction_log")
#define TK_LOG_WARN JLOGGER_WARN_S("prediction_log")
#define TK_LOG_ERROR JLOGGER_ERROR_S("prediction_log")
#define TK_LOG_FATAL JLOGGER_CRITICAL_S("prediction_log")
#define TK_LOG_EVERY_N_DEBUG(n) JLOGGER_DEBUG_S_EN(n, "prediction_log")
#define TK_LOG_EVERY_N_INFO(n) JLOGGER_INFO_S_EN(n, "prediction_log")
#define TK_LOG_EVERY_N_WARN(n) JLOGGER_WARN_S_EN(n, "prediction_log")
#define TK_LOG_EVERY_N_ERROR(n) JLOGGER_ERROR_S_EN(n, "prediction_log")
#else
#include <glog/logging.h>
#define TK_LOG_DEBUG DLOG(INFO)
#define TK_LOG_INFO LOG(INFO)
#define TK_LOG_WARN LOG(WARNING)
#define TK_LOG_ERROR LOG(ERROR)
#define TK_LOG_FATAL LOG(FATAL)
#define TK_LOG_EVERY_N_DEBUG(n) DLOG_LOG_EVERY_N(INFO)
#define TK_LOG_EVERY_N_INFO(n) LOG_EVERY_N(INFO, n)
#define TK_LOG_EVERY_N_WARN(n) LOG_EVERY_N(WARNING, n)
#define TK_LOG_EVERY_N_ERROR(n) LOG_EVERY_N(ERROR, n)
#endif

#endif  // TK_PREDICTION_LOG_H_
