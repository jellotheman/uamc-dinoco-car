#include <charconv>
#include <csignal>
#include <cstdio>
#include <cstring>

#include <sys/prctl.h>
#include <unistd.h>

int main(int argc, char ** argv)
{
  int owner_pid = 0;
  if (argc < 3) {
    std::fputs("Usage: owned_process OWNER_PID COMMAND [ARG ...]\n", stderr);
    return 2;
  }
  const auto end = argv[1] + std::strlen(argv[1]);
  const auto owner = std::from_chars(argv[1], end, owner_pid);
  if (owner.ec != std::errc{} || owner.ptr != end || owner_pid <= 1) {
    std::fputs("Invalid launch owner PID\n", stderr);
    return 2;
  }
  // The simulator launches its children directly. If launch dies before a
  // shutdown, stop those processes and discard any retained Gazebo target.
  if (prctl(PR_SET_PDEATHSIG, SIGKILL) == -1) {
    std::perror("Cannot bind process to launch lifetime");
    return 1;
  }
  if (getppid() != owner_pid) {
    return 1;
  }
  execvp(argv[2], argv + 2);
  std::perror("Cannot launch process");
  return 1;
}
