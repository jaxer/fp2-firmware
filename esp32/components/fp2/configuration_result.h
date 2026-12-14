#pragma once
#include "configuration_reader.h"
#include <cstddef>

namespace fp2_wire {
// No truncation is published as valid readback. The caller owns the buffer.
bool format_configuration_result(const ConfigurationReader::Result &result,
                                 char *text, size_t capacity);
}  // namespace fp2_wire
