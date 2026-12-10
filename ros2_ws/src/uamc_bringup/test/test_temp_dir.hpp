// A scratch directory for a test, removed whatever way the test ends.
//
// It lives under $TMPDIR when that is set and under the test's working directory otherwise (the
// build tree under ctest), never under a fixed system path, so an interrupted run leaves its
// leftovers where a clean build removes them. Removal does not throw and does not assert: it runs
// from destructors, including those that run while a failed test unwinds.
#pragma once

#include <stdlib.h>

#include <filesystem>
#include <stdexcept>
#include <string>
#include <system_error>

namespace uamc::test
{

class TempDir
{
public:
  /// `prefix` names the directory, for example "uamc-sweep-test".
  explicit TempDir(const std::string & prefix)
  {
    namespace fs = std::filesystem;
    const char * env = std::getenv("TMPDIR");
    std::error_code ignored;
    const fs::path base = (env != nullptr && env[0] != '\0') ? fs::path(env) : fs::current_path(ignored);
    std::string pattern = (base / (prefix + "-XXXXXX")).string();
    if (::mkdtemp(pattern.data()) == nullptr) {
      throw std::runtime_error("cannot create a scratch directory under " + base.string());
    }
    path_ = pattern;
  }

  ~TempDir()
  {
    std::error_code ignored;
    std::filesystem::remove_all(path_, ignored);
  }

  TempDir(const TempDir &) = delete;
  TempDir & operator=(const TempDir &) = delete;

  const std::string & path() const {return path_;}
  std::string file(const std::string & name) const {return path_ + "/" + name;}

private:
  std::string path_;
};

}  // namespace uamc::test
