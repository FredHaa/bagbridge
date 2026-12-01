#pragma once

#include <stdexcept>

namespace bagbridge {

/// Base class for all errors thrown by bagbridge.
class Error : public std::runtime_error {
public:
  using std::runtime_error::runtime_error;
};

/// The input (bag file, message definition, serialized message) is malformed or unsupported.
class FormatError : public Error {
public:
  using Error::Error;
};

/// Two message types cannot be mapped onto each other.
class TypeError : public Error {
public:
  using Error::Error;
};

}  // namespace bagbridge
