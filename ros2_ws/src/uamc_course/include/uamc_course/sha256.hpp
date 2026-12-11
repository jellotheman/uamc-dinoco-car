#pragma once

#include <string>

namespace uamc_course
{

/// Lower-case hex SHA-256 of `bytes` (OpenSSL libcrypto EVP; no local
/// implementation of the hash).
std::string sha256_hex(const std::string & bytes);

}  // namespace uamc_course
