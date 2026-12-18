import numpy as np

from migen import *
from migen.genlib.cdc import *

from litex.gen import *

def gen_lut(freq_a=10e6, freq_b=62.5e6):
    p_a = round(1e12/freq_a) # ps
    p_b = round(1e12/freq_b) # ps
    lcm = np.lcm(p_a, p_b)
    m_a = int(lcm // p_b)
    m_b = int(lcm // p_a)
    ps_unit = p_a / m_a
    print(f"{m_a} possible phase positions, phase shifts of {ps_unit} ps")
    lut = []
    for ps in np.arange(0, p_a, ps_unit/2): # ps iter over possible lock positions
        pattern = []
        for t in range(0, lcm, p_b): # t iter over clk_b rising edges to sample clk_a
            clk_a = 1 if (t + ps) % p_a >= p_a / 2 else 0
            pattern.append(clk_a)
        lut.append((ps, pattern)) 
    return lut, m_a, ps_unit

def val_for_pattern(pat): # pat is a list of integers, 0s and 1s
    return int(''.join(map(str, pat)), 2)

class AuxClkPhaseSampler(LiteXModule):
    def __init__(self, freq_aux, freq_sampler=62.5e6):
        LiteXModule.__init__(self)
        self.aux_clk = Signal() # aux clk input
        self.csync_pps = Signal() # PPS input
        
        size_phase = 8
        self.locksweep_phase = Signal(size_phase)

        lut, m_a, ps_unit = gen_lut(freq_aux, freq_sampler)

        # -- sampler
        sampled = Signal()
        self.specials += MultiReg(
                i = self.aux_clk,
                o = sampled,
                )

        shift_reg = Signal(m_a)
        self.sync += shift_reg.eq(Cat(shift_reg[1:], sampled))

        pattern = Signal(m_a)
        counter = Signal(size_phase)
        self.sync += counter.eq(Mux((counter == 0) | self.csync_pps,
                                    m_a - 1,
                                    counter - 1))
        
        self.sync += If(counter == 0,
                        pattern.eq(shift_reg))

        self.sync += [If((pattern == val_for_pattern(lut[i*2][1])) | (pattern == val_for_pattern(lut[i*2-1][1])),
                          self.locksweep_phase.eq(i + 1)) for i in range(m_a)]


