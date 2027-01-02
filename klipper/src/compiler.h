#ifndef __COMPILER_H
#define __COMPILER_H
// Low level definitions for C languange and gcc compiler.

// Compiler barrier: stops the compiler from reordering memory accesses
// across it.
#define barrier() __asm__ __volatile__("": : :"memory")

// Branch prediction hints: the condition is expected true / false.
#define likely(x)       __builtin_expect(!!(x), 1)
#define unlikely(x)     __builtin_expect(!!(x), 0)

// Function and variable attributes: never inline, always inline, keep the
// symbol visible, function does not return.
#define noinline __attribute__((noinline))
#ifndef __always_inline
#define __always_inline inline __attribute__((always_inline))
#endif
#define __visible __attribute__((externally_visible))
#define __noreturn __attribute__((noreturn))

// Attribute for packed structures, and for aligning an object or placing it
// in a named section.
#define PACKED __attribute__((packed))
#ifndef __aligned
#define __aligned(x) __attribute__((aligned(x)))
#endif
#ifndef __section
#define __section(S) __attribute__((section(S)))
#endif

// Array element count; round x up (ALIGN) or down (ALIGN_DOWN) to a multiple
// of the power of two a.
#define ARRAY_SIZE(a) (sizeof(a) / sizeof(a[0]))
#define ALIGN(x,a)              __ALIGN_MASK(x,(typeof(x))(a)-1)
#define __ALIGN_MASK(x,mask)    (((x)+(mask))&~(mask))
#define ALIGN_DOWN(x,a)         ((x) & ~((typeof(x))(a)-1))

// Given a pointer to a member, returns a pointer to the structure of the
// given type that contains it.
#define container_of(ptr, type, member) ({                      \
        const typeof( ((type *)0)->member ) *__mptr = (ptr);    \
        (type *)( (char *)__mptr - offsetof(type,member) );})

// Turns a macro argument into a string (after expanding it) and pastes two
// tokens together (after expanding them).
#define __stringify_1(x)        #x
#define __stringify(x)          __stringify_1(x)

#define ___PASTE(a,b) a##b
#define __PASTE(a,b) ___PASTE(a,b)

// Integer division of n by d rounded up, and of x by divisor rounded to the
// nearest integer.
#define DIV_ROUND_UP(n,d) (((n) + (d) - 1) / (d))
#define DIV_ROUND_CLOSEST(x, divisor)({                 \
            typeof(divisor) __divisor = divisor;        \
            (((x) + ((__divisor) / 2)) / (__divisor));  \
        })

#endif // compiler.h
