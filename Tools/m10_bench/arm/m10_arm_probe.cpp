/**
 * Milestone 10: Cortex-M7 (STM32H743, FPv5-D16) build probe for the experimental estimators.
 * Compiled only to measure code size and static stack usage (-fstack-usage); it is NOT run and does
 * NOT measure execution time. Each extern "C" entry point exercises one filter operation so the
 * linker-visible symbols and .su records map to individual operations.
 */
#include "Algorithms/Navigation/Experimental/BiasAwareVerticalLkf.hpp"
#include "Algorithms/Navigation/Experimental/ErrorStateKf.hpp"
#include "Algorithms/Navigation/Experimental/M10Fusion.hpp"

using namespace pg::m10;

template <typename F>
static ApplyResult step(F& f, const FusionEvent& e)
{
    f.predictTo(e.tAcq);
    return f.apply(e, 0.0f, LatePolicy::AcqAtFilterTime);
}

static BiasAwareVerticalLkf<float> gLkfF;
static BiasAwareVerticalLkf<double> gLkfD;
static ErrorStateKf<float, false> gEskf15F;
static ErrorStateKf<float, true> gEskf16F;
static ErrorStateKf<double, true> gEskf16D;
static FusionFrontEnd<ErrorStateKf<float, true>, 192, 8> gFe16(gEskf16F, {LatePolicy::AcqReplay, 300u, 50u});

extern "C" {
int m10_lkf_float_step(const FusionEvent* e) { return static_cast<int>(step(gLkfF, *e).outcome); }
int m10_lkf_double_step(const FusionEvent* e) { return static_cast<int>(step(gLkfD, *e).outcome); }
int m10_eskf15_float_step(const FusionEvent* e) { return static_cast<int>(step(gEskf15F, *e).outcome); }
int m10_eskf16_float_step(const FusionEvent* e) { return static_cast<int>(step(gEskf16F, *e).outcome); }
int m10_eskf16_double_step(const FusionEvent* e) { return static_cast<int>(step(gEskf16D, *e).outcome); }
int m10_eskf16_float_frontend_replay(const FusionEvent* e) { return static_cast<int>(gFe16.process(*e).outcome); }
}
