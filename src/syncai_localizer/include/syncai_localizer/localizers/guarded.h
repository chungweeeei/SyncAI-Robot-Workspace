#pragma once
#include <mutex>
#include <utility>

// A value and the mutex that guards it, as one object: the value is reached
// only through lock(), which holds the mutex for as long as the returned
// handle lives. Rust's Mutex<T> / MutexGuard, so that "this field is under
// that lock" is a type and not a comment.
//
// Never take one Guarded's lock while holding another's: copy what you need
// out of the first and let its handle go. Nothing here detects it.
template <typename T>
class Guarded
{
public:
  class Locked
  {
  public:
    Locked(std::mutex & mutex, T & value) : m_lock(mutex), m_value(&value) {}
    T * operator->() const { return m_value; }
    T & operator*() const { return *m_value; }

  private:
    std::unique_lock<std::mutex> m_lock;
    T * m_value;
  };

  template <typename... Args>
  explicit Guarded(Args &&... args) : m_value(std::forward<Args>(args)...)
  {
  }

  Locked lock() { return Locked(m_mutex, m_value); }

private:
  std::mutex m_mutex;
  T m_value;
};
