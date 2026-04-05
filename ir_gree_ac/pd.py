##
##
## Copyright (C) 2026 XCD <xcdanswer@gmail.com>
##
## This program is free software; you can redistribute it and/or modify
## it under the terms of the GNU General Public License as published by
## the Free Software Foundation; either version 3 of the License, or
## (at your option) any later version.
##
## This program is distributed in the hope that it will be useful,
## but WITHOUT ANY WARRANTY; without even the implied warranty of
## MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
## GNU General Public License for more details.
##
## You should have received a copy of the GNU General Public License
## along with this program; if not, see <http://www.gnu.org/licenses/>.
##


import sigrokdecode as srd
from common.srdhelper import bitpack_msb

class SamplerateError(Exception):
    pass

class DecoderError(Exception):
    pass

(
    ANN_BIT, ANN_START, ANN_CONNECT, ANN_END,
    ANN_VAL, 
) = range(5)

class Decoder(srd.Decoder):
    api_version = 3
    id = 'ir_gree_ac_recv'
    name = 'IR GREE AC RECV'
    longname = 'IR GREE AC RECV BY HS0038'
    desc = 'INPUT DATA IR GREE AC RECV BY HS0038.'
    license = 'gplv3+'
    inputs = ['logic']
    outputs = []
    tags = ['IR']
    channels = (
        {'id': 'din', 'name': 'DIN', 'desc': 'DIN data line'},
    )
    annotations = (
        ('bit', 'Bit'),
        ('start', 'START'),
        ('val', 'VAL'),
        ('connect', 'CONNECT'),
        ('end', 'END'),
    )
    annotation_rows = (
        ('bits', 'Bits', (ANN_BIT, ANN_START, ANN_CONNECT, ANN_END,)),
        ('val_line', 'VAL_LINE', (ANN_VAL,)),
    )
    options = (
        {'id': 'wireorder', 'desc': 'val',
         'default': 'R',
         'values': ('XX', 'R')},
    )

    def __init__(self):
        self.reset()

    def reset(self):
        self.samplerate = None
        self.bits = []

    def start(self):
        self.out_ann = self.register(srd.OUTPUT_ANN)

    def metadata(self, key, value):
        if key == srd.SRD_CONF_SAMPLERATE:
            self.samplerate = value

    def putg(self, ss, es, cls, text):
        self.put(ss, es, self.out_ann, [cls, text])

    def handle_bits(self):
        val_str = ['{:02x}'.format(bitpack_msb(self.bits, 0))]
        self.putg(self.bits[0][1], self.bits[-1][2], ANN_VAL, val_str)
        self.bits.clear()

    def handle_bit(self, ss, es, value, ann_late = False):
        if not ann_late:
            text = ['{:d}'.format(value)]
            self.putg(ss, es, ANN_BIT, text)
        item = (value, ss, es)
        self.bits.append(item)
        if (self.bidx % 8 == 0 or self.bidx == 35):
            self.handle_bits()
            if (self.bidx == 35):
                self.bidx = 0
        if ann_late:
            text = ['{:d}'.format(value)]
            self.putg(ss, es, ANN_BIT, text)

    def decode(self):
        if not self.samplerate:
            raise SamplerateError('Cannot decode without samplerate.')
        self.bidx = 0
        cond_bit_starts = {0: 'r'}
        cond_inbit_edge = {0: 'f'}
        cond_reset_pulse = {'skip': int(self.samplerate * 50e-3)}
        conds = [cond_bit_starts, cond_inbit_edge, cond_reset_pulse]
        ss_bit, inv_bit, es_bit = None, None, None
        pin, = self.wait({0: 'l'})
        inv_bit = self.samplenum
        check_reset = False
        while True:
            pin, = self.wait(conds)

            if check_reset and self.matched[2]:
                self.bits.clear()

            if self.matched[1]: # and pin:
                check_reset = False
                if ss_bit and inv_bit:
                    es_bit = self.samplenum
                    period = es_bit - ss_bit
                    duty = inv_bit - ss_bit
                    # Ideal duty for T0H: 33%, T1H: 66%.
                    bit_value = 1 if (duty / period) < 0.42 else 0
                    if (duty / period < 0.02):
                        self.putg(ss_bit, es_bit, ANN_BIT, ['END'])
                    elif (duty / period < 0.04):
                        self.putg(ss_bit, es_bit, ANN_BIT, ['JOINT'])
                    elif (duty / period > 0.6 and period > self.samplerate * 9e-3):
                        self.putg(ss_bit, es_bit, ANN_BIT, ['START'])
                        self.bidx = 0
                    else:
                        self.bidx = self.bidx + 1     
                        self.handle_bit(ss_bit, es_bit, bit_value)      
                ss_bit, inv_bit, es_bit = self.samplenum, None, None
            if self.matched[0]: # and not pin:
                check_reset = True
                inv_bit = self.samplenum
