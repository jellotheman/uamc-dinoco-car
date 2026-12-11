#include "uamc_course/sha256.hpp"

#include <openssl/evp.h>

#include <memory>
#include <stdexcept>

namespace uamc_course
{

std::string sha256_hex(const std::string & bytes)
{
  const std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> ctx(EVP_MD_CTX_new(), EVP_MD_CTX_free);
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned int length = 0;
  if (!ctx || EVP_DigestInit_ex(ctx.get(), EVP_sha256(), nullptr) != 1 ||
    EVP_DigestUpdate(ctx.get(), bytes.data(), bytes.size()) != 1 ||
    EVP_DigestFinal_ex(ctx.get(), digest, &length) != 1)
  {
    throw std::runtime_error("SHA-256 computation failed");
  }
  static const char hex[] = "0123456789abcdef";
  std::string text;
  text.reserve(2U * length);
  for (unsigned int i = 0; i < length; ++i) {
    text.push_back(hex[digest[i] >> 4U]);
    text.push_back(hex[digest[i] & 0x0FU]);
  }
  return text;
}

}  // namespace uamc_course
