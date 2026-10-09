// ======================================================================
// \title  RecordLine.hpp
// \brief  One line of a flight recording (JSON Lines), built in a fixed-size buffer: shared by the
//         simulators of the vehicles (HeliSim, RoverSim), so that their recordings have the same format
// ======================================================================

#ifndef MissionTestKit_RecordLine_HPP
#define MissionTestKit_RecordLine_HPP

#include <Fw/FPrimeBasicTypes.hpp>
#include <Fw/Types/Assert.hpp>
#include <Fw/Types/format.hpp>

#include <cmath>
#include <cstdarg>
#include <cstring>

namespace MissionTestKit {

//! Builds one line of the flight recording in a fixed-size buffer. A line that does not fit is
//! marked as overflowed and must not be written (a truncated line would break the JSON Lines file).
template <FwSizeType CAPACITY>
class RecordLine {
  public:
    RecordLine() : m_used(0), m_first(true), m_overflow(false) { this->m_buffer[0] = '\0'; }

    //! Append formatted text
    void text(const char* format, ...) __attribute__((format(printf, 2, 3))) {
        if (this->m_overflow) {
            return;
        }
        va_list args;
        va_start(args, format);
        const Fw::FormatStatus status =
            Fw::stringFormat(this->m_buffer + this->m_used, CAPACITY - this->m_used, format, args);
        va_end(args);
        if (status != Fw::FormatStatus::SUCCESS) {
            this->m_overflow = true;
            return;
        }
        this->m_used += static_cast<FwSizeType>(std::strlen(this->m_buffer + this->m_used));
        FW_ASSERT(this->m_used < CAPACITY, static_cast<FwAssertArgType>(this->m_used));
    }

    //! Append a number of an array (null if not finite)
    void number(F64 value, int decimals) {
        const char* separator = this->m_first ? "" : ",";
        this->m_first = false;
        if (std::isfinite(value)) {
            this->text("%s%.*f", separator, decimals, value);
        } else {
            this->text("%snull", separator);
        }
    }

    //! Append a boolean of an array as 0 or 1
    void flag(bool value) { this->number(value ? 1.0 : 0.0, 0); }

    //! Append bytes in base64
    void base64(const U8* data, U32 size) {
        static const char TABLE[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        const FwSizeType needed = 4 * ((static_cast<FwSizeType>(size) + 2) / 3);
        if (this->m_overflow || (this->m_used + needed >= CAPACITY)) {
            this->m_overflow = true;
            return;
        }
        for (U32 i = 0; i < size; i += 3) {
            const U32 b0 = data[i];
            const U32 b1 = (i + 1 < size) ? data[i + 1] : 0u;
            const U32 b2 = (i + 2 < size) ? data[i + 2] : 0u;
            const U32 triple = (b0 << 16) | (b1 << 8) | b2;
            this->m_buffer[this->m_used++] = TABLE[(triple >> 18) & 0x3Fu];
            this->m_buffer[this->m_used++] = TABLE[(triple >> 12) & 0x3Fu];
            this->m_buffer[this->m_used++] = (i + 1 < size) ? TABLE[(triple >> 6) & 0x3Fu] : '=';
            this->m_buffer[this->m_used++] = (i + 2 < size) ? TABLE[triple & 0x3Fu] : '=';
        }
        this->m_buffer[this->m_used] = '\0';
    }

    const char* get() const { return this->m_buffer; }
    FwSizeType size() const { return this->m_used; }
    bool overflowed() const { return this->m_overflow; }

  private:
    char m_buffer[CAPACITY];
    FwSizeType m_used;
    bool m_first;
    bool m_overflow;
};

}  // namespace MissionTestKit

#endif
