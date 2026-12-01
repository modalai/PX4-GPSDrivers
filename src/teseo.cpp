/****************************************************************************
 *
 *   Copyright (c) 2024 ModalAI Inc. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name ModalAI nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file teseo.cpp
 *
 * STMicro Teseo LIV3F/LIV4F GPS driver implementation.
 * Fully self-contained message handling — does not call base class handleMessage(), due to it handling messages differently. 
 *
 * Teseo NMEA epoch message order (confirmed from raw NMEA captures):
 *   LIV3: RMC -> GGA -> GST -> GSA(x2-3) -> GSV(pages) -> KFCOV -> PSTMPV
 *   LIV4: KFCOV -> PSTMPVRAW -> RMC -> GGA -> GST -> GSA(x2-6) -> GSV(pages)
 *
 * Publish triggers:
 *   LIV3: PSTMPV  (last message in epoch) — requires all flags set
 *   LIV4: GSA     (last message before GSV) — requires all flags set
 *
 * Epoch integrity (LIV3): UTC timestamp from RMC must match PSTMPV.
 *   LIV3 timestamps are 100% consistent across all tested captures.
 *  
 *
 * Startup checks messages before querying or configuring the receiver.
 * LIV3 vs LIV4 detection:
 *   - PSTMPV present   -> LIV3 (vertical velocity only, ddd.d precision)
 *   - PSTMPVRAW present -> LIV4 (position + NED velocity, ddd.ddd precision)
 */

#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
#include <ctime>
#include <cstdarg>

#include "teseo.h"

#ifndef M_PI_F
# define M_PI_F 3.14159265358979323846f
#endif

#define NMEA_UNUSED(x) (void)x;
#define TESEO_WARN(...)  {GPS_WARN(__VA_ARGS__);}

GPSDriverTeseo::GPSDriverTeseo(GPSCallbackPtr callback, void *callback_user,
			       sensor_gps_s *gps_position,
			       satellite_info_s *satellite_info,
			       float heading_offset, TeseoStartupState *startup_state) :
	GPSDriverNMEA(callback, callback_user, gps_position, satellite_info, heading_offset),
	_startup_state(startup_state ? *startup_state : _local_startup_state)
{
}

namespace
{
int hexDigit(char c)
{
	if (c >= '0' && c <= '9') { return c - '0'; }
	if (c >= 'A' && c <= 'F') { return c - 'A' + 10; }
	if (c >= 'a' && c <= 'f') { return c - 'a' + 10; }
	return -1;
}

bool chipToken(const char *text, const char *token)
{
	const auto alphanumeric = [](char c) {
		return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z');
	};
	for (const char *p = text; (p = strstr(p, token)) != nullptr; ++p) {
		if ((p == text || !alphanumeric(p[-1])) && !alphanumeric(p[strlen(token)])) { return true; }
	}
	return false;
}
} // namespace

const char *GPSDriverTeseo::configVariantName(TeseoVariant variant)
{
	return variant == TeseoVariant::Liv3 ? "LIV3" : variant == TeseoVariant::Liv4 ? "LIV4" : "unknown";
}

unsigned GPSDriverTeseo::configTargetBaudrate(TeseoVariant variant)
{
	return variant == TeseoVariant::Liv4 ? 230400 : 115200;
}

uint16_t GPSDriverTeseo::configExpected(TeseoVariant variant)
{
	return Common | (variant == TeseoVariant::Liv4 ? PVRAW : PV);
}

void GPSDriverTeseo::configLogf(const char *format, ...)
{
	char message[192];
	va_list args;
	va_start(args, format);
	vsnprintf(message, sizeof(message), format, args);
	va_end(args);
	GPS_WARN("Teseo config: %s", message);
}

bool GPSDriverTeseo::configSend(const char *body)
{
	uint8_t checksum = 0;
	for (const char *p = body; *p; ++p) { checksum ^= static_cast<uint8_t>(*p); }
	char command[96];
	const int size = snprintf(command, sizeof(command), "$%s*%02X\r\n", body, checksum);
	if (size <= 0 || size >= static_cast<int>(sizeof(command))) { return false; }
	return write(command, size) == size;
}

bool GPSDriverTeseo::configReadOnce(unsigned timeout_ms)
{
	uint8_t buffer[128];
	const uint64_t before = gps_absolute_time();
	const int size = read(buffer, sizeof(buffer), static_cast<int>(timeout_ms));
	if (size < 0 || size > static_cast<int>(sizeof(buffer))) { _config_read_error = true; return false; }
	for (int i = 0; i < size; ++i) { configConsume(buffer[i]); }
	// Avoid spinning if the transport returns immediately.
	if (gps_absolute_time() == before) { configSleep(1); }
	return true;
}

void GPSDriverTeseo::configConsume(uint8_t byte)
{
	if (byte == '$') {
		_config_length = 0;
		_config_line[_config_length++] = '$';
		return;
	}
	if (_config_length == 0) { return; }
	if (_config_length >= sizeof(_config_line) - 1 || byte == '\r' || byte == '\n') {
		_config_length = 0;
		return;
	}
	_config_line[_config_length++] = static_cast<char>(byte);
	// Finish after the checksum; CR/LF may be absent.
	if (_config_length >= 5 && _config_line[_config_length - 3] == '*') {
		_config_line[_config_length] = '\0';
		configSentence();
		_config_length = 0;
	}
}

void GPSDriverTeseo::configSentence()
{
	uint8_t checksum = 0;
	for (size_t i = 1; i < _config_length - 3; ++i) { checksum ^= static_cast<uint8_t>(_config_line[i]); }
	const int hi = hexDigit(_config_line[_config_length - 2]);
	const int lo = hexDigit(_config_line[_config_length - 1]);
	if (hi < 0 || lo < 0 || checksum != ((hi << 4) | lo)) { return; }
	++_config_valid_sentences;
	_config_line[_config_length - 3] = '\0';

	// Only inspect version and boot messages for chip IDs.
	if (!strncmp(_config_line, "$PSTMVER,", 9) || !strncmp(_config_line, "$PSTMGETSWVER,", 14)
	    || !strncmp(_config_line, "$GPTXT,", 7) || !strncmp(_config_line, "$GNTXT,", 7)) {
		const bool liv3 = chipToken(_config_line, "STA8090");
		const bool liv4 = chipToken(_config_line, "STA8041");
		const TeseoVariant found = liv4 ? TeseoVariant::Liv4 : liv3 ? TeseoVariant::Liv3 : TeseoVariant::Unknown;
		if ((liv3 && liv4) || (found != TeseoVariant::Unknown && _config_version != TeseoVariant::Unknown && found != _config_version)) {
			_config_version_conflict = true;
		} else if (found != TeseoVariant::Unknown) {
			_config_version = found;
		}
	}

	// Match full message IDs; PSTMPVRAW is not PSTMPV.
	if (_config_length >= 10 && _config_line[6] == ',' && _config_line[1] == 'G') {
		const char *id = _config_line + 3;
		if (!strncmp(id, "RMC,", 4)) { _config_messages |= RMC; }
		else if (!strncmp(id, "GGA,", 4)) { _config_messages |= GGA; }
		else if (!strncmp(id, "GSA,", 4)) { _config_messages |= GSA; }
		else if (!strncmp(id, "GST,", 4)) { _config_messages |= GST; }
		else if (!strncmp(id, "GSV,", 4)) { _config_messages |= GSV; }
	}
	if (!strncmp(_config_line, "$PSTMKFCOV,", 11)) { _config_messages |= KFCOV; }
	if (!strncmp(_config_line, "$PSTMPV,", 8)) { _config_messages |= PV; }
	if (!strncmp(_config_line, "$PSTMPVRAW,", 11)) { _config_messages |= PVRAW; }

	if (_config_query_id && !strncmp(_config_line, "$PSTMSETPAR,", 12)) {
		char *end = nullptr;
		const unsigned id = strtoul(_config_line + 12, &end, 10);
		if (id == _config_query_id && end && *end == ',') {
			const char *start = end + 1;
			const unsigned long value = strtoul(start, &end, 16);
			if (end != start && *end == '\0' && value <= UINT32_MAX) {
				_config_query_value = static_cast<uint32_t>(value);
				_config_query_received = true;
			}
		}
	}
}

bool GPSDriverTeseo::configFindBaudrate(unsigned preferred)
{
	const unsigned candidates[] = {preferred, 115200, 230400, 9600, 38400, 57600, 460800, 19200};
	for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); ++i) {
		const unsigned baud = candidates[i];
		if (!baud) { continue; }
		bool duplicate = false;
		for (size_t j = 0; j < i; ++j) { duplicate |= candidates[j] == baud; }
		if (duplicate) { continue; }
		if (setBaudrate(baud) != 0) { continue; }
		_config_length = 0;
		_config_valid_sentences = 0;
		_config_messages = 0;
		configSleep(100);
		const uint64_t until = gps_absolute_time() + 1500000;
		while (gps_absolute_time() < until) {
			if (!configReadOnce(50)) { break; }
			if (_config_valid_sentences) {
				_config_baudrate = baud;
				return true;
			}
		}
	}
	return false;
}

TeseoVariant GPSDriverTeseo::configIdentify()
{
	for (unsigned attempt = 1; attempt <= 3; ++attempt) {
		if (!configSend("PSTMGETSWVER,255")) { continue; }
		const uint64_t until = gps_absolute_time() + VersionWaitMs * 1000ULL;
		while (gps_absolute_time() < until) {
			if (!configReadOnce(50)) { break; }
			if (_config_version_conflict) { return TeseoVariant::Unknown; }
			if (_config_version != TeseoVariant::Unknown) {
				return _config_version;
			}
		}
		// Keep delayed replies across attempts.
	}
	configLogf("receiver identification unavailable; trying LIV3 configuration");
	return TeseoVariant::Unknown;
}

bool GPSDriverTeseo::configObserve(TeseoVariant variant, unsigned timeout_ms)
{
	_config_messages = 0;
	_config_valid_sentences = 0;
	_config_read_error = false;
	const uint64_t until = gps_absolute_time() + timeout_ms * 1000ULL;
	while (gps_absolute_time() < until) {
		if (!configReadOnce(50)) { return false; }
		if ((_config_messages & configExpected(variant)) == configExpected(variant)) { return true; }
		if (variant == TeseoVariant::Unknown
		    && (_config_messages & configExpected(TeseoVariant::Liv4)) == configExpected(TeseoVariant::Liv4)) { return true; }
	}
	return false;
}

bool GPSDriverTeseo::configGetParameter(unsigned id, uint32_t &value)
{
	_config_query_id = id;
	for (unsigned attempt = 1; attempt <= 3; ++attempt) {
		_config_query_received = false;
		char body[40];
		snprintf(body, sizeof(body), "PSTMGETPAR,%u", id);
		if (!configSend(body)) { continue; }
		const uint64_t until = gps_absolute_time() + 2000000;
		while (gps_absolute_time() < until) {
			if (!configReadOnce(50)) { break; }
			if (_config_query_received) {
				value = _config_query_value;
				_config_query_id = 0;
				return true;
			}
		}
	}
	_config_query_id = 0;
	configLogf("CDB %u read failed; will not overwrite an unknown bitfield", id);
	return false;
}

bool GPSDriverTeseo::configSetParameter(unsigned id, const char *value)
{
	char body[64];
	snprintf(body, sizeof(body), "PSTMSETPAR,%u,%s", id, value);
	if (!configSend(body)) { return false; }
	// Allow the receiver to process each command.
	const uint64_t until = gps_absolute_time() + 350000;
	while (gps_absolute_time() < until) { if (!configReadOnce(50)) { return false; } }
	return true;
}

bool GPSDriverTeseo::configApplyProfile(TeseoVariant variant)
{
	// Apply the desired configuration while preserving unrelated bits.
	struct Field { unsigned id; uint32_t set; uint32_t clear; uint32_t value; };
	Field fields[] = {
		{1200, 0x0051100c, 0x0faec8b0, 0},
		{1201, 0x0808004e, 0x01920011, 0},
		{1227, 0x040003c0, 0x00005817, 0},
		{1228, variant == TeseoVariant::Liv4 ? 0x4000u : 1u, variant == TeseoVariant::Liv4 ? 0x2001u : 0x6000u, 0},
		{1270, 0, 1, 0},
		{1268, 0, 1, 0},
	};
	for (auto &field : fields) {
		if (!configGetParameter(field.id, field.value)) { return false; }
	}
	for (const auto &field : fields) {
		char value[16];
		snprintf(value, sizeof(value), "0x%08lX", static_cast<unsigned long>((field.value | field.set) & ~field.clear));
		if (!configSetParameter(field.id, value)) { return false; }
	}
	const char *baud = variant == TeseoVariant::Liv4 ? "0x0b" : "0x0a";
	if (!configSetParameter(3102, baud) || !configSetParameter(1102, baud)
	    || !configSetParameter(1130, "0x00")
	    || !configSetParameter(1303, variant == TeseoVariant::Liv4 ? "1.000000e-01" : "2.000000e-01")
	    || !configSetParameter(1257, "0x00000000") || !configSetParameter(1258, "0x00000000")
	    || !configSetParameter(1121, "0x33") || !configSetParameter(1128, "0x03")) { return false; }

	if (!configSend("PSTMSAVEPAR")) { return false; }
	configSleep(1000);
	if (!configSend("PSTMSRR")) { return false; }
	configSleep(3000);
	_config_baudrate = configTargetBaudrate(variant);
	_config_length = 0;
	if (setBaudrate(_config_baudrate) != 0) { return false; }
	return true;
}

int GPSDriverTeseo::configFail(const char *reason)
{
	_startup_state.configuration_blocked = true;
	configLogf("configuration failed: %s; passive retries only", reason);
	return -1;
}

int GPSDriverTeseo::configure(unsigned &baudrate, const GPSConfig &config)
{
	if (config.output_mode != OutputMode::GPS) {
		configLogf("ERROR: Teseo automatic configuration supports GPS output only");
		return -1;
	}
	if (!configFindBaudrate(baudrate)) { return -1; }
	baudrate = _config_baudrate;
	// Check messages passively; no satellite fix or version query is needed.
	TeseoVariant profile = _startup_state.complete ? _startup_state.variant : TeseoVariant::Unknown;
	bool valid = configObserve(profile, ObserveMs);
	if (valid && profile == TeseoVariant::Unknown) {
		profile = (_config_messages & PVRAW) ? TeseoVariant::Liv4 : TeseoVariant::Liv3;
	}
	// After success or a failed configuration, only allow passive retries.
	if (!valid && (_startup_state.complete || _startup_state.configuration_blocked)) {
		return -1;
	}
	if (!valid) {
		// Missing serial data is not evidence of an unconfigured receiver.
		if (_config_read_error || !_config_valid_sentences) {
			return -1;
		}
		if (!_startup_state.version_queried) {
			_startup_state.variant = configIdentify();
			_startup_state.version_queried = true;
			if (_config_version_conflict) { return configFail("conflicting LIV3/LIV4 version responses"); }
		}
		profile = _startup_state.variant == TeseoVariant::Unknown ? TeseoVariant::Liv3 : _startup_state.variant;
	}
	while (!valid) {
		bool &attempted = profile == TeseoVariant::Liv4 ? _startup_state.tried_liv4 : _startup_state.tried_liv3;
		if (attempted) { return configFail("profile already attempted"); }
		attempted = true;
		configLogf("configuring %s", configVariantName(profile));
		if (!configApplyProfile(profile)) { return configFail("configuration command/read/reconnect failed"); }
		baudrate = _config_baudrate;
		valid = configObserve(profile, VerifyMs);
		if (valid) {
			configLogf("%s configuration successful", configVariantName(profile));
			break;
		}
		if (_startup_state.variant == TeseoVariant::Unknown && profile == TeseoVariant::Liv3
		    && (_config_messages & Common) == Common && !(_config_messages & PV)) {
			configLogf("LIV3 profile missing PSTMPV; trying LIV4 configuration once");
			profile = TeseoVariant::Liv4;
		} else {
			return configFail("receiver did not produce expected message set after reboot");
		}
	}
	_startup_state.variant = profile;
	_startup_state.complete = true;
	_is_liv4 = profile == TeseoVariant::Liv4;
	_variant_detected = true;
	return 0;
}

int GPSDriverTeseo::handleMessage(int len)
{
	char *endp;

	if (len < 7) {
		return 0;
	}

	int uiCalcComma = 0;

	for (int i = 0; i < len; i++) {
		if (_rx_buffer[i] == ',') { uiCalcComma++; }
	}

	char *bufptr = (char *)(_rx_buffer + 6);
	int ret = 0;
	bool sat_info_updated = false;

	// ================================================================================
	// RMC — first message of LIV3 epoch, provides time + horizontal velocity + cog rad
	// ================================================================================
	if ((memcmp(_rx_buffer + 3, "RMC,", 4) == 0) && (uiCalcComma >= 11)) {

		double utc_time = 0.0;
		char Status = 'V';
		double lat = 0.0, lon = 0.0;
		float ground_speed_K = 0.f;
		float track_true = 0.f;
		int nmea_date = 0;
		float Mag_var = 0.f;
		char ns = '?', ew = '?';
		NMEA_UNUSED(Mag_var);

		if (bufptr && *(++bufptr) != ',') { utc_time = strtod(bufptr, &endp); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { Status = *(bufptr++); }
		if (bufptr && *(++bufptr) != ',') { lat = strtod(bufptr, &endp); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { ns = *(bufptr++); }
		if (bufptr && *(++bufptr) != ',') { lon = strtod(bufptr, &endp); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { ew = *(bufptr++); }
		if (bufptr && *(++bufptr) != ',') { ground_speed_K = strtof(bufptr, &endp); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { track_true = strtof(bufptr, &endp); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { nmea_date = static_cast<int>(strtol(bufptr, &endp, 10)); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { Mag_var = strtof(bufptr, &endp); bufptr = endp; }

		_epoch_rmc_utc = utc_time;

		if (ns == 'S') { lat = -lat; }
		if (ew == 'W') { lon = -lon; }

		if (Status == 'V') {
			_gps_position->fix_type = 0;
		}

		float track_rad = track_true * M_PI_F / 180.0f;
		if (track_rad > M_PI_F) {
			track_rad -= 2.f * M_PI_F;
		}

		float velocity_ms = ground_speed_K / 1.9438445f;
		float velocity_north = velocity_ms * cosf(track_rad);
		float velocity_east  = velocity_ms * sinf(track_rad);

		_gps_position->vel_m_s = velocity_ms;
		_gps_position->cog_rad = track_rad;
		_gps_position->c_variance_rad = 0.1f;

		// LIV3: horizontal velocity from RMC
		// LIV4: PSTMPVRAW provides vel_n/vel_e, RMC still provides vel_m_s/cog
		if (!_is_liv4) {
			_gps_position->vel_n_m_s = velocity_north;
			_gps_position->vel_e_m_s = velocity_east;
			_gps_position->vel_ned_valid = true;
		}

		// Time
		int utc_hour = static_cast<int>(utc_time / 10000);
		int utc_minute = static_cast<int>((utc_time - utc_hour * 10000) / 100);
		double utc_sec = static_cast<double>(utc_time - utc_hour * 10000 - utc_minute * 100);
		int nmea_day = static_cast<int>(nmea_date / 10000);
		int nmea_mth = static_cast<int>((nmea_date - nmea_day * 10000) / 100);
		int nmea_year = static_cast<int>(nmea_date - nmea_day * 10000 - nmea_mth * 100);

		struct tm timeinfo = {};
		timeinfo.tm_year = nmea_year + 100;
		timeinfo.tm_mon = nmea_mth - 1;
		timeinfo.tm_mday = nmea_day;
		timeinfo.tm_hour = utc_hour;
		timeinfo.tm_min = utc_minute;
		timeinfo.tm_sec = int(utc_sec);
		timeinfo.tm_isdst = 0;

#ifndef NO_MKTIME
		time_t epoch = mktime(&timeinfo);

		if (epoch > GPS_EPOCH_SECS) {
			uint64_t usecs = static_cast<uint64_t>((utc_sec - static_cast<uint64_t>(utc_sec)) * 1000000);

			if (!_clock_set) {
				timespec ts{};
				ts.tv_sec = epoch;
				ts.tv_nsec = usecs * 1000;
				setClock(ts);
				_clock_set = true;
			}

			_gps_position->time_utc_usec = static_cast<uint64_t>(epoch) * 1000000ULL;
			_gps_position->time_utc_usec += usecs;
		} else {
			_gps_position->time_utc_usec = 0;
		}

#else
		_gps_position->time_utc_usec = 0;
#endif
		_TESEO_time_received = true;

	// =========================================================================
	// GGA — position, fix type, satellites
	// =========================================================================
	} else if ((memcmp(_rx_buffer + 3, "GGA,", 4) == 0) && (uiCalcComma >= 14)) {

		double utc_time = 0.0, lat = 0.0, lon = 0.0;
		float alt = 0.f, geoid_h = 0.f;
		float hdop = 99.9f, dgps_age = NAN;
		int num_of_sv = 0, fix_quality = 0;
		char ns = '?', ew = '?';
		NMEA_UNUSED(dgps_age);
		NMEA_UNUSED(utc_time);

		if (bufptr && *(++bufptr) != ',') { utc_time = strtod(bufptr, &endp); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { lat = strtod(bufptr, &endp); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { ns = *(bufptr++); }
		if (bufptr && *(++bufptr) != ',') { lon = strtod(bufptr, &endp); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { ew = *(bufptr++); }
		if (bufptr && *(++bufptr) != ',') { fix_quality = strtol(bufptr, &endp, 10); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { num_of_sv = strtol(bufptr, &endp, 10); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { hdop = strtof(bufptr, &endp); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { alt = strtof(bufptr, &endp); bufptr = endp; }
		while (*(++bufptr) != ',') {} // skip M
		if (bufptr && *(++bufptr) != ',') { geoid_h = strtof(bufptr, &endp); bufptr = endp; }
		while (*(++bufptr) != ',') {} // skip M
		if (bufptr && *(++bufptr) != ',') { dgps_age = strtof(bufptr, &endp); bufptr = endp; }

		if (ns == 'S') { lat = -lat; }
		if (ew == 'W') { lon = -lon; }

		// LIV3: position from GGA. LIV4: PSTMPVRAW overrides position.
		if (!_is_liv4) {
			_gps_position->latitude_deg = int(lat * 0.01) + (lat * 0.01 - int(lat * 0.01)) * 100.0 / 60.0;
			_gps_position->longitude_deg = int(lon * 0.01) + (lon * 0.01 - int(lon * 0.01)) * 100.0 / 60.0;
			_gps_position->altitude_msl_m = static_cast<double>(alt);
			_gps_position->altitude_ellipsoid_m = static_cast<double>(alt + geoid_h);
		}

		_gps_position->hdop = hdop;

		if (fix_quality <= 0) {
			_gps_position->fix_type = 0;
		} else {
			if (fix_quality == 5) { fix_quality = 3; }
			_gps_position->fix_type = 3 + fix_quality - 1;
		}

		// Before fix, GGA reports tracked sats which is misleading for OSD
		if (_gps_position->fix_type > 0) {
			_gps_position->satellites_used = static_cast<int>(num_of_sv);
		} else {
			_gps_position->satellites_used = 0;
		}

		_TESEO_pos_received = true;
		_teseo_pos_timestamp = gps_absolute_time();
		_last_timestamp_time = _teseo_pos_timestamp;

	// =========================================================================
	// GST — position accuracy (eph, epv)
	// =========================================================================
	} else if ((memcmp(_rx_buffer + 3, "GST,", 4) == 0) && (uiCalcComma == 8)) {

		double utc_time = 0.0;
		float lat_err = 0.f, lon_err = 0.f, alt_err = 0.f;
		float min_err = 0.f, maj_err = 0.f, deg_from_north = 0.f, rms_err = 0.f;
		NMEA_UNUSED(utc_time);
		NMEA_UNUSED(min_err);
		NMEA_UNUSED(maj_err);
		NMEA_UNUSED(deg_from_north);
		NMEA_UNUSED(rms_err);

		if (bufptr && *(++bufptr) != ',') { utc_time = strtod(bufptr, &endp); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { rms_err = strtof(bufptr, &endp); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { maj_err = strtof(bufptr, &endp); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { min_err = strtof(bufptr, &endp); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { deg_from_north = strtof(bufptr, &endp); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { lat_err = strtof(bufptr, &endp); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { lon_err = strtof(bufptr, &endp); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { alt_err = strtof(bufptr, &endp); bufptr = endp; }

		_gps_position->eph = sqrtf(lat_err * lat_err + lon_err * lon_err);
		_gps_position->epv = alt_err;

		_TESEO_eph_received = true;

	// =========================================================================
	// GSA — DOP values, publish trigger for LIV4
	// =========================================================================
	} else if ((memcmp(_rx_buffer + 3, "GSA,", 4) == 0) && (uiCalcComma >= 17)) {

		char M_pos = ' ';
		int fix_mode = 0;
		int sat_id[12] {};
		float pdop = 99.9f, hdop = 99.9f, vdop = 99.9f;
		NMEA_UNUSED(M_pos);
		NMEA_UNUSED(sat_id);
		NMEA_UNUSED(pdop);

		if (bufptr && *(++bufptr) != ',') { M_pos = *(bufptr++); }
		if (bufptr && *(++bufptr) != ',') { fix_mode = strtol(bufptr, &endp, 10); bufptr = endp; }

		for (int y = 0; y < 12; y++) {
			if (bufptr && *(++bufptr) != ',') { sat_id[y] = strtol(bufptr, &endp, 10); bufptr = endp; }
		}

		if (bufptr && *(++bufptr) != ',') { pdop = strtof(bufptr, &endp); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { hdop = strtof(bufptr, &endp); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { vdop = strtof(bufptr, &endp); bufptr = endp; }

		// Only use GSA for DOP values, not fix_type.
		// Multiple GSA lines arrive per epoch (one per constellation).
		// Empty constellation GSAs report fix_mode=1 which would incorrectly
		// overwrite the valid fix_type already set by GGA.
		if (fix_mode > 1) {
			_gps_position->hdop = static_cast<float>(hdop);
			_gps_position->vdop = static_cast<float>(vdop);
		}

		// LIV4: GSA is the last standard message before GSV — publish here
		if (_is_liv4) {
			ret = tryPublishEpoch();
		}

	// =========================================================================
	// GSV — satellite info (PRN, CN0, elevation, azimuth)
	// =========================================================================
	} else if ((memcmp(_rx_buffer + 3, "GSV,", 4) == 0) && (uiCalcComma >= 3)) {

		int all_page_num = 0, this_page_num = 0, tot_sv_visible = 0;
		struct gsv_sat {
			int svid;
			int elevation;
			int azimuth;
			int snr;
		} sat[4] {};

		if (bufptr && *(++bufptr) != ',') { all_page_num = strtol(bufptr, &endp, 10); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { this_page_num = strtol(bufptr, &endp, 10); bufptr = endp; }
		if (bufptr && *(++bufptr) != ',') { tot_sv_visible = strtol(bufptr, &endp, 10); bufptr = endp; }

		if ((this_page_num < 1) || (this_page_num > all_page_num) || (tot_sv_visible < 0)) {
			return 0;
		}

		const uint64_t page_start = static_cast<uint64_t>(this_page_num - 1) * 4;

		if (page_start > static_cast<uint64_t>(tot_sv_visible)) {
			return 0;
		}

		// Track GSV counts per constellation prefix
		if (memcmp(_rx_buffer, "$GP", 3) == 0) {
			_sat_num_gpgsv = tot_sv_visible;
		} else if (memcmp(_rx_buffer, "$GL", 3) == 0) {
			_sat_num_glgsv = tot_sv_visible;
		} else if (memcmp(_rx_buffer, "$GA", 3) == 0) {
			_sat_num_gagsv = tot_sv_visible;
		} else if (memcmp(_rx_buffer, "$GB", 3) == 0) {
			_sat_num_gbgsv = tot_sv_visible;
		} else if (memcmp(_rx_buffer, "$BD", 3) == 0) {
			_sat_num_bdgsv = tot_sv_visible;
		}

		const int remaining_satellites = tot_sv_visible - static_cast<int>(page_start);
		const int satellites_in_message = (uiCalcComma - 3) / 4;
		const int satellites_in_page = remaining_satellites < satellites_in_message ?
					       remaining_satellites : satellites_in_message;
		const int satellites_to_parse = satellites_in_page < 4 ? satellites_in_page : 4;

		if (_satellite_info) {
			uint64_t now = gps_absolute_time();

			for (int y = 0; y < satellites_to_parse; y++) {
				if (bufptr && *(++bufptr) != ',') { sat[y].svid = strtol(bufptr, &endp, 10); bufptr = endp; }
				if (bufptr && *(++bufptr) != ',') { sat[y].elevation = strtol(bufptr, &endp, 10); bufptr = endp; }
				if (bufptr && *(++bufptr) != ',') { sat[y].azimuth = strtol(bufptr, &endp, 10); bufptr = endp; }
				if (bufptr && *(++bufptr) != ',') { sat[y].snr = strtol(bufptr, &endp, 10); bufptr = endp; }

				if (sat[y].svid == 0 || sat[y].snr == 0) {
					continue;
				}

				/*
				 * Map NMEA PRNs to the UBX NAV-SVINFO svid scheme (same IDs as the
				 * UBX driver), keyed by the GSV talker since PRNs overlap across
				 * constellations. LIV4 emits native PRNs, LIV3 an offset; strip to
				 * native, then apply the UBX ranges. BeiDou is widened past UBX's 37
				 * cap to fit the whole constellation without overlap.
				 *
				 *   GPS -> 1-32   GLONASS -> 65-96   SBAS -> 120-158
				 *   BeiDou -> 33-64, 159-189   QZSS -> 193-202   Galileo -> 211-246
				 */
				int raw = sat[y].svid;
				int svid_mapped = raw;

				if (memcmp(_rx_buffer, "$GP", 3) == 0) {
					// GPS 1-32 and SBAS 120-158 pass through; NMEA SBAS 33-64 -> 120-151
					if (raw >= 33 && raw <= 64) { svid_mapped = raw + 87; }
				} else if (memcmp(_rx_buffer, "$GL", 3) == 0) {
					svid_mapped = (raw <= 32) ? raw + 64 : raw;
				} else if (memcmp(_rx_buffer, "$GA", 3) == 0) {
					int nat = (raw > 300) ? raw - 300 : raw;
					svid_mapped = nat + 210;
				} else if (memcmp(_rx_buffer, "$GB", 3) == 0 || memcmp(_rx_buffer, "$BD", 3) == 0) {
					int nat = (raw > 150) ? raw - 150 : raw;
					svid_mapped = (nat <= 32) ? nat + 32 : nat + 126;
				} else if (memcmp(_rx_buffer, "$GQ", 3) == 0) {
					svid_mapped = (raw <= 10) ? raw + 192 : raw;
				}

				_sat_buf.upsert(static_cast<uint8_t>(svid_mapped),
						static_cast<uint8_t>(sat[y].snr > 0),
						static_cast<uint8_t>(sat[y].snr),
						static_cast<uint8_t>(sat[y].elevation),
						static_cast<uint8_t>(sat[y].azimuth),
						now);
			}

			publishSatelliteInfo();
			sat_info_updated = true;
		}

	// =========================================================================
	// PSTMPV — LIV3 vertical velocity (last message in LIV3 epoch)
	// =========================================================================
	} else if ((memcmp(_rx_buffer + 1, "PSTMPV,", 7) == 0) && (uiCalcComma == 22)) {

		if (!_variant_detected) {
			_is_liv4 = false;
			_variant_detected = true;
			TESEO_WARN("Teseo LIV3 detected (PSTMPV)");
		}

		handlePSTMPV((char *)(_rx_buffer + 7));

		// LIV3 publish trigger
		ret = tryPublishEpoch();

	// =========================================================================
	// PSTMPVRAW — LIV4 position + NED velocity (first timestamped msg in LIV4 epoch)
	// =========================================================================
	} else if ((memcmp(_rx_buffer + 1, "PSTMPVRAW,", 10) == 0) && (uiCalcComma == 15)) {

		if (!_variant_detected) {
			_is_liv4 = true;
			_variant_detected = true;
			TESEO_WARN("Teseo LIV4 detected (PSTMPVRAW)");
		}

		handlePSTMPVRAW((char *)(_rx_buffer + 10));

	// =========================================================================
	// PSTMKFCOV — Kalman filter covariance (VelStd for sacc)
	// =========================================================================
	} else if ((memcmp(_rx_buffer + 1, "PSTMKFCOV,", 10) == 0) && (uiCalcComma == 8)) {

		handlePSTMKFCOV((char *)(_rx_buffer + 10));
		_TESEO_sacc_received = true;
	}

	// Satellite info publish
	if (sat_info_updated) {
		ret |= 2;
	}

	return ret;
}

void GPSDriverTeseo::handlePSTMPV(char *bufptr)
{
	/*
	 * PSTMPV — LIV3 vertical velocity (last message in LIV3 epoch).
	 * Horizontal velocity comes from RMC. Position from GGA. eph/epv from GST.
	 *
	 * Field 1:  UTC timestamp (for epoch verification)
	 * Field 10: Velocity Vertical/Up component (m/s) — ddd.d precision
	 */
	char *endp;
	double utc_time = 0.0;

	if (bufptr && *(++bufptr) != ',') { utc_time = strtod(bufptr, &endp); bufptr = endp; }

	// Skip fields 2-9 (lat, ns, lon, ew, alt, M, vel_n, vel_e)
	for (int i = 0; i < 8; i++) {
		if (bufptr) { bufptr = strchr(bufptr + 1, ','); }
	}

	// Field 10: Velocity Vertical/Up (m/s)
	float vel_v = 0.f;

	if (bufptr && *(++bufptr) != ',') { vel_v = strtof(bufptr, &endp); bufptr = endp; }

	if (!isnan(vel_v) && _gps_position->fix_type > 0) {
		_gps_position->vel_d_m_s = -vel_v;  // "up" -> NED "down"
	}

	// Epoch verification: PSTMPV UTC must match RMC UTC (100% reliable on LIV3)
	_TESEO_vel_received = true;

	double utc_diff = utc_time - _epoch_rmc_utc;
	if (utc_diff < 0) { utc_diff = -utc_diff; }

	if (_epoch_rmc_utc > 0 && utc_time > 0 && utc_diff > 0.001) {
		_TESEO_vel_received = false;
	}
}

void GPSDriverTeseo::handlePSTMPVRAW(char *bufptr)
{
	/*
	 * PSTMPVRAW — LIV4 position + NED velocity (first timestamped msg in LIV4 epoch).
	 *
	 * $PSTMPVRAW,UTC,lat,NS,lon,EW,qual,sats,hdop,alt,M,geoid,M,vel_n,vel_e,vel_v*cs
	 */
	char *endp;

	double lat = 0.0, lon = 0.0;
	float alt = 0.f, geoid_h = 0.f;
	char ns = '?', ew = '?';
	float vel_n = 0.f, vel_e = 0.f, vel_v = 0.f;
	int gps_qual = 0;

	// Field 1: UTC (skip — epoch matching for LIV4 deferred)
	if (bufptr && *(++bufptr) != ',') { strtod(bufptr, &endp); bufptr = endp; }

	if (bufptr && *(++bufptr) != ',') { lat = strtod(bufptr, &endp); bufptr = endp; }
	if (bufptr && *(++bufptr) != ',') { ns = *(bufptr++); }
	if (bufptr && *(++bufptr) != ',') { lon = strtod(bufptr, &endp); bufptr = endp; }
	if (bufptr && *(++bufptr) != ',') { ew = *(bufptr++); }
	if (bufptr && *(++bufptr) != ',') { gps_qual = strtol(bufptr, &endp, 10); bufptr = endp; }

	// Skip sats, hdop
	if (bufptr && *(++bufptr) != ',') { strtol(bufptr, &endp, 10); bufptr = endp; }
	if (bufptr && *(++bufptr) != ',') { strtof(bufptr, &endp); bufptr = endp; }

	// Altitude
	if (bufptr && *(++bufptr) != ',') { alt = strtof(bufptr, &endp); bufptr = endp; }

	// Skip alt unit M, geoid, geoid unit M
	if (bufptr && *(++bufptr) != ',') { bufptr++; }
	if (bufptr && *(++bufptr) != ',') { geoid_h = strtof(bufptr, &endp); bufptr = endp; }
	if (bufptr && *(++bufptr) != ',') { bufptr++; }

	// Velocity NED
	if (bufptr && *(++bufptr) != ',') { vel_n = strtof(bufptr, &endp); bufptr = endp; }
	if (bufptr && *(++bufptr) != ',') { vel_e = strtof(bufptr, &endp); bufptr = endp; }
	if (bufptr && *(++bufptr) != ',') { vel_v = strtof(bufptr, &endp); bufptr = endp; }

	if (gps_qual > 0) {
		if (ns == 'S') { lat = -lat; }
		if (ew == 'W') { lon = -lon; }

		_gps_position->latitude_deg = int(lat * 0.01) + (lat * 0.01 - int(lat * 0.01)) * 100.0 / 60.0;
		_gps_position->longitude_deg = int(lon * 0.01) + (lon * 0.01 - int(lon * 0.01)) * 100.0 / 60.0;
		_gps_position->altitude_msl_m = static_cast<double>(alt);
		_gps_position->altitude_ellipsoid_m = static_cast<double>(alt + geoid_h);

		_gps_position->vel_n_m_s = vel_n;
		_gps_position->vel_e_m_s = vel_e;
		_gps_position->vel_d_m_s = -vel_v;
		_gps_position->vel_ned_valid = true;
	} else {
		_gps_position->vel_ned_valid = false;
	}

	_TESEO_vel_received = true;
	_TESEO_pos_received = true;
	_teseo_pos_timestamp = gps_absolute_time();
	_last_timestamp_time = _teseo_pos_timestamp;
}

void GPSDriverTeseo::handlePSTMKFCOV(char *bufptr)
{
	/*
	 * PSTMKFCOV — Teseo Kalman filter covariance.
	 * Field 5: VelStd (m/s) — used as s_variance_m_s (sacc).
	 */
	char *endp;
	float vel_std = 0.f;

	// Skip fields 1-4
	if (bufptr && *(++bufptr) != ',') { strtof(bufptr, &endp); bufptr = endp; }
	if (bufptr && *(++bufptr) != ',') { strtof(bufptr, &endp); bufptr = endp; }
	if (bufptr && *(++bufptr) != ',') { strtof(bufptr, &endp); bufptr = endp; }
	if (bufptr && *(++bufptr) != ',') { strtof(bufptr, &endp); bufptr = endp; }

	// Field 5: VelStd (m/s)
	if (bufptr && *(++bufptr) != ',') { vel_std = strtof(bufptr, &endp); bufptr = endp; }

	_gps_position->s_variance_m_s = vel_std;
}

int GPSDriverTeseo::tryPublishEpoch()
{
	int ret = 0;

	if (_TESEO_pos_received && _TESEO_vel_received && _TESEO_eph_received &&
	    _TESEO_time_received && _TESEO_sacc_received) {

		_gps_position->timestamp = _teseo_pos_timestamp;
		_gps_position->timestamp_time_relative = (int32_t)(_last_timestamp_time - _gps_position->timestamp);
		_clock_set = false;

		_TESEO_pos_received = false;
		_TESEO_vel_received = false;
		_TESEO_eph_received = false;
		_TESEO_time_received = false;
		_TESEO_sacc_received = false;

		_rate_count_vel++;
		_rate_count_lat_lon++;
		ret = 1;
	}

	return ret;
}

void GPSDriverTeseo::publishSatelliteInfo()
{
	uint64_t now = gps_absolute_time();

	_sat_buf.evictStale(now, SAT_STALE_TIMEOUT_US);

	// Sort by SNR descending
	for (uint8_t i = 0; i < _sat_buf.count; i++) {
		for (uint8_t j = i + 1; j < _sat_buf.count; j++) {
			if (_sat_buf.sats[j].snr > _sat_buf.sats[i].snr) {
				SatEntry swap = _sat_buf.sats[i];
				_sat_buf.sats[i] = _sat_buf.sats[j];
				_sat_buf.sats[j] = swap;
			}
		}
	}

	uint8_t publish_count = (_sat_buf.count < satellite_info_s::SAT_INFO_MAX_SATELLITES)
				? _sat_buf.count : satellite_info_s::SAT_INFO_MAX_SATELLITES;

	for (uint8_t i = 0; i < publish_count; i++) {
		_satellite_info->svid[i]      = _sat_buf.sats[i].svid;
		_satellite_info->used[i]      = _sat_buf.sats[i].used;
		_satellite_info->snr[i]       = _sat_buf.sats[i].snr;
		_satellite_info->elevation[i] = _sat_buf.sats[i].elevation;
		_satellite_info->azimuth[i]   = _sat_buf.sats[i].azimuth;
		_satellite_info->prn[i]       = _sat_buf.sats[i].svid;
	}

	for (uint8_t i = publish_count; i < satellite_info_s::SAT_INFO_MAX_SATELLITES; i++) {
		_satellite_info->svid[i]      = 0;
		_satellite_info->used[i]      = 0;
		_satellite_info->snr[i]       = 0;
		_satellite_info->elevation[i] = 0;
		_satellite_info->azimuth[i]   = 0;
		_satellite_info->prn[i]       = 0;
	}

	_satellite_info->count = publish_count;
	_satellite_info->timestamp = now;
}
