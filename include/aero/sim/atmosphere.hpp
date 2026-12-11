// ISA troposphere density. Used by the plant only.
#pragma once

#include "aero/core/simd.hpp"

namespace aero {

template <class S>
inline S isa_density(const S& h) noexcept {
  // rho = 1.225 * (1 - 2.25577e-5 h)^4.25588 = 1.225 * exp(4.25588 * log(1 - 2.25577e-5 h))
  return S(1.225) * vexp(S(4.25588) * vlog(S(1.0) - S(2.25577e-5) * h));
}

}  // namespace aero
