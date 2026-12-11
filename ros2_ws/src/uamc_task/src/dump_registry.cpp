// Writes the task registry as JSON for the launch layer: dump_registry <output file>.
#include <fstream>
#include <iostream>

#include "uamc_task/task_definition.hpp"

int main(int argc, char ** argv)
{
  if (argc != 2) {
    std::cerr << "usage: dump_registry <output.json>\n";
    return 2;
  }
  std::ofstream out(argv[1]);
  out << uamc::task::registry_json();
  return out ? 0 : 1;
}
