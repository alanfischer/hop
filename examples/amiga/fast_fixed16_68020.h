#pragma once

// fixed16's multiply and divide in one 68020 instruction each, plugged in through
// fixed16's hooks: -include fast_fixed16_68020.h -DHOP_FIXED16_MUL_RAW=fast_mul16
// -DHOP_FIXED16_DIV_RAW=fast_div16 -DHOP_FIXED16_FUSED=fast_fused16 (the last for the
// fused sums of products, hop/math/fused.h). All give the same bits as hop's own code.
//
// GCC builds (int64_t)a * b on a 68020 from three 43-cycle multiplies (two muls.l for
// the cross terms and a mulu.l) and the code to sign-extend their operands; muls.l
// with a register pair gives the whole signed 64-bit product at once. fixed16's result
// is the product's middle 32 bits.
//
// GCC divides a 64-bit dividend by calling libgcc's __divdi3, a general 64-by-64
// routine: about 2000 cycles a call here. divs.l divides a register pair by 32 bits
// in one instruction, truncating toward zero as C does.

#include <cstdint>

static inline int32_t fast_mul16(int32_t a, int32_t b) {
#if defined(__mc68020__) || defined(__mc68030__) || defined(__mc68040__)
	int32_t hi, lo = a;
	__asm__("muls.l %2,%0:%1" : "=d"(hi), "+d"(lo) : "dmi"(b) : "cc");
	return static_cast<int32_t>((static_cast<uint32_t>(hi) << 16) | (static_cast<uint32_t>(lo) >> 16));
#else
	return static_cast<int32_t>((static_cast<int64_t>(a) * b) >> 16);
#endif
}

// The fused sums of products (hop/math/fused.h): each product whole, from one muls.l,
// summed in a pair of 32-bit registers with add.l/addx.l and rounded to nearest once.
// GCC builds the same from uint64_t, but moves its halves around and spills them.
struct fast_fused16 {
	struct acc {
		uint32_t hi = 0, lo = 0;
#if defined(__mc68020__) || defined(__mc68030__) || defined(__mc68040__)
		acc operator+(acc b) const {
			acc r = *this;
			__asm__("add.l %3,%1\n\taddx.l %2,%0" : "+d"(r.hi), "+d"(r.lo) : "d"(b.hi), "d"(b.lo) : "cc");
			return r;
		}
		acc operator-(acc b) const {
			acc r = *this;
			__asm__("sub.l %3,%1\n\tsubx.l %2,%0" : "+d"(r.hi), "+d"(r.lo) : "d"(b.hi), "d"(b.lo) : "cc");
			return r;
		}
#else
		acc operator+(acc b) const { return from(to() + b.to()); }
		acc operator-(acc b) const { return from(to() - b.to()); }
#endif
		uint64_t to() const { return (static_cast<uint64_t>(hi) << 32) | lo; }
		static acc from(uint64_t v) {
			acc r;
			r.hi = static_cast<uint32_t>(v >> 32);
			r.lo = static_cast<uint32_t>(v);
			return r;
		}
	};
	static acc mul(int32_t a, int32_t b) {
#if defined(__mc68020__) || defined(__mc68030__) || defined(__mc68040__)
		acc r;
		int32_t hi, lo = a;
		__asm__("muls.l %2,%0:%1" : "=d"(hi), "+d"(lo) : "dmi"(b) : "cc");
		r.hi = static_cast<uint32_t>(hi);
		r.lo = static_cast<uint32_t>(lo);
		return r;
#else
		return acc::from(static_cast<uint64_t>(static_cast<int64_t>(a) * b));
#endif
	}
	// The middle 32 bits of the sum plus a half.
	static int32_t round(acc s) {
		acc half;
		half.lo = 0x8000u;
		s = s + half;
		return static_cast<int32_t>((s.hi << 16) | (s.lo >> 16));
	}
};

static inline int32_t fast_div16(int32_t a, int32_t b) {
	if (b == 0)
		return a >= 0 ? INT32_MAX : INT32_MIN;
#if defined(__mc68020__) || defined(__mc68030__) || defined(__mc68040__)
	// a·2^16 as a 64-bit pair: the high word a >> 16, the low word a << 16.
	int32_t hi = a >> 16;
	int32_t lo = static_cast<int32_t>(static_cast<uint32_t>(a) << 16);
	char overflow;
	__asm__("divs.l %3,%0:%1\n\tsvs %2" : "+d"(hi), "+d"(lo), "=d"(overflow) : "dmi"(b) : "cc");
	if (!overflow)
		return lo;
	// The quotient doesn't fit in 32 bits (divs.l then leaves its registers alone):
	// rare, so take the long way to the same low 32 bits as hop's code.
#endif
	return static_cast<int32_t>(static_cast<uint32_t>(static_cast<int64_t>(a) * 65536 / b));
}
