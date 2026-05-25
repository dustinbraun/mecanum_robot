#ifndef MECBASE_STATUS_H
#define MECBASE_STATUS_H

namespace mecbase {
namespace status {

const int k_not_inited = 0;
const int k_stopped    = 1;
const int k_started    = 2;

void init();

int get();

void set(int status);

} // namespace status
} // namespace mecbase

#endif // MECBASE_STATUS_H
