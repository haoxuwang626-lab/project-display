#define SINGLE_FILE
/**
  ******************************************************************************
  * @file    defines.hh
  * @author  Pierre-Emmanuel Novac <penovac@unice.fr>, Université Côte d'Azur, LEAT, France
  * @version 2.1.0
  * @date    10 january 2024
  * @brief   Global C pre-processor definitions to use to build all source files (incl. CMSIS-NN)
  */

/* CMSIS-NN round mode definition */
#if defined(WITH_CMSIS_NN) || defined(WITH_NMSIS_NN)


#define ARM_NN_TRUNCATE 1
#define RISCV_NN_TRUNCATE 1

#endif // defined(WITH_CMSIS_NN) || defined(WITH_NMSIS_NN)
/**
  ******************************************************************************
  * @file    number.hh
  * @author  Pierre-Emmanuel Novac <penovac@unice.fr>, LEAT, CNRS, Université Côte d'Azur, France
  * @version 1.0.0
  * @date    2 february 2021
  * @brief   Template generating plain C code for the implementation of Convolutional Neural Networks on MCU
  */

#ifdef __cplusplus
extern "C" {
#endif

#ifndef __NUMBER_H__
#define __NUMBER_H__

#include <stdint.h>
#include <stddef.h>
#include <math.h>

#ifdef TRAPV_SHIFT
#include <limits.h>
#include <stdio.h>
#include <assert.h>
#endif

#ifdef WITH_CMSIS_NN
#include "arm_nnfunctions.h"
#endif

#define _clamp_to(type, number) clamp_to_number_t_ ## type (number)
#define clamp_to(type, number) _clamp_to(type, number)
#define _scale(type, number, scale_factor, round_mode) scale_number_t_ ## type (number, scale_factor, round_mode)
#define scale(type, number, scale_factor, round_mode) _scale(type, number, scale_factor, round_mode)
#define _scale_and_clamp_to(type, number, scale_factor, round_mode) scale_and_clamp_to_number_t_ ## type (number, scale_factor, round_mode)
#define scale_and_clamp_to(type, number, scale_factor, round_mode) _scale_and_clamp_to(type, number, scale_factor, round_mode)

typedef enum {
  ROUND_MODE_NONE,
  ROUND_MODE_FLOOR,
  ROUND_MODE_NEAREST,
} round_mode_t;

// Idea 1: Write the smallest min max interval of the net, could be an issue for hybrid int type network
// Idea 2: listing any interval and add type in name in a switch case like <- better but painfull
// #define NUMBER_MIN		// Max value for this numeric type
// #define NUMBER_MAX		// Min value for this numeric type

// // Idea 1: List of all types and write any corresponding function 
// typedef  number_t;		// Standard size numeric type used for weights and activations
// typedef  long_number_t;	// Long numeric type used for intermediate results

#define NUMBER_MIN_INT32_T -2147483648
#define NUMBER_MAX_INT32_T 2147483647

static inline int64_t min_int32_t(
    int64_t a,
    int64_t b) {
	if (a <= b)
		return a;
	return b;
}

static inline int64_t max_int32_t(
    int64_t a,
    int64_t b) {
	if (a >= b)
		return a;
	return b;
}

static inline int64_t scale_number_t_int32_t(
  int64_t number, int scale_factor, round_mode_t round_mode) {


  if (scale_factor <= 0) {
#ifdef TRAPV_SHIFT
    // Check for possible overflow of left shift
    if (number > INT64_MAX >> -scale_factor) {
      fprintf(stderr,
              "Error: scale() overflow, number=%ld, scale_factor=%d, limit=%d\n",
              number,
              scale_factor,
              INT16_MAX >> -scale_factor);
      assert(number <= INT64_MAX >> -scale_factor);
    }
#endif
    // No rounding to apply when shifting left
    return number << - scale_factor;
  } else {
    if (round_mode == ROUND_MODE_NEAREST) {
      number += (1 << (scale_factor - 1)); // +0.5 in fixed-point
    }
    return number >> scale_factor;
  }
}
static inline int32_t clamp_to_number_t_int32_t(
  int64_t number) {
	return (int32_t) max_int32_t(
      NUMBER_MIN_INT32_T,
      min_int32_t(
        NUMBER_MAX_INT32_T, number));
}
static inline int32_t scale_and_clamp_to_number_t_int32_t(
  int64_t number, int scale_factor, round_mode_t round_mode) {
#ifdef WITH_CMSIS_NN
  // Not really CMSIS-NN but use SSAT anyway
  if (scale_factor <= 0) {
    // No rounding to apply when shifting left
    return __SSAT(number << - scale_factor, sizeof(int32_t) * 8);
  } else {
    if (round_mode == ROUND_MODE_NEAREST) {
      number += (1 << (scale_factor - 1)); // +0.5 in fixed-point
    }
    return __SSAT(number >> scale_factor, sizeof(int32_t) * 8);
  }
#else
  number = scale_number_t_int32_t(number, scale_factor, round_mode);
  return clamp_to_number_t_int32_t(number);
#endif
}

#define NUMBER_MIN_INT16_T -32768
#define NUMBER_MAX_INT16_T 32767

static inline int32_t min_int16_t(
    int32_t a,
    int32_t b) {
	if (a <= b)
		return a;
	return b;
}

static inline int32_t max_int16_t(
    int32_t a,
    int32_t b) {
	if (a >= b)
		return a;
	return b;
}

static inline int32_t scale_number_t_int16_t(
  int32_t number, int scale_factor, round_mode_t round_mode) {


  if (scale_factor <= 0) {
#ifdef TRAPV_SHIFT
    // Check for possible overflow of left shift
    if (number > INT32_MAX >> -scale_factor) {
      fprintf(stderr,
              "Error: scale() overflow, number=%d, scale_factor=%d, limit=%d\n",
              number,
              scale_factor,
              INT16_MAX >> -scale_factor);
      assert(number <= INT32_MAX >> -scale_factor);
    }
#endif
    // No rounding to apply when shifting left
    return number << - scale_factor;
  } else {
    if (round_mode == ROUND_MODE_NEAREST) {
      number += (1 << (scale_factor - 1)); // +0.5 in fixed-point
    }
    return number >> scale_factor;
  }
}
static inline int16_t clamp_to_number_t_int16_t(
  int32_t number) {
	return (int16_t) max_int16_t(
      NUMBER_MIN_INT16_T,
      min_int16_t(
        NUMBER_MAX_INT16_T, number));
}
static inline int16_t scale_and_clamp_to_number_t_int16_t(
  int32_t number, int scale_factor, round_mode_t round_mode) {
#ifdef WITH_CMSIS_NN
  // Not really CMSIS-NN but use SSAT anyway
  if (scale_factor <= 0) {
    // No rounding to apply when shifting left
    return __SSAT(number << - scale_factor, sizeof(int16_t) * 8);
  } else {
    if (round_mode == ROUND_MODE_NEAREST) {
      number += (1 << (scale_factor - 1)); // +0.5 in fixed-point
    }
    return __SSAT(number >> scale_factor, sizeof(int16_t) * 8);
  }
#else
  number = scale_number_t_int16_t(number, scale_factor, round_mode);
  return clamp_to_number_t_int16_t(number);
#endif
}




static inline void int64_t_to_float(int64_t * tabint, float * tabfloat, long tabdim, int scale_factor){
  for (int i=0; i<tabdim; i++){
    tabfloat[i] = (float)tabint[i] / (1<<scale_factor);
  }
}

static inline void int32_t_to_float(int32_t * tabint, float * tabfloat, long tabdim, int scale_factor){
  for (int i=0; i<tabdim; i++){
    tabfloat[i] = (float)tabint[i] / (1<<scale_factor);
  }
}

static inline void int16_t_to_float(int16_t * tabint, float * tabfloat, long tabdim, int scale_factor){
  for (int i=0; i<tabdim; i++){
    tabfloat[i] = ((float)tabint[i]) / (1<<scale_factor);
  }
}

static inline void int8_t_to_float(int8_t * tabint, float * tabfloat, long tabdim, int scale_factor){
  for (int i=0; i<tabdim; i++){
    tabfloat[i] = ((float)tabint[i]) / (1<<scale_factor);
  }
}
#endif //__NUMBER_H__

#ifdef __cplusplus
} // extern "C"
#endif
/**
  ******************************************************************************
  * @file    conv1d.hh
  * @author  Pierre-Emmanuel Novac <penovac@unice.fr>, LEAT, CNRS, Université Côte d'Azur, France
  * @version V2.0
  * @date    24 january 2023
  * @brief   Template generating plain C code for the implementation of Convolutional Neural Networks on MCU
  */

#ifndef _CNN__0_H_
#define _CNN__0_H_

#ifndef SINGLE_FILE
#include "number.h"
#endif

#define INPUT_CHANNELS      3
#define INPUT_SAMPLES       40
#define CONV_FILTERS        8
#define CONV_KERNEL_SIZE    3
#define CONV_STRIDE         1

#define ZEROPADDING_LEFT    0
#define ZEROPADDING_RIGHT   0

#define CONV_OUTSAMPLES     ( ( (INPUT_SAMPLES - CONV_KERNEL_SIZE + ZEROPADDING_LEFT + ZEROPADDING_RIGHT) / CONV_STRIDE ) + 1 )

typedef int16_t cnn__0_output_type[CONV_OUTSAMPLES][CONV_FILTERS];

#if 0
void cnn__0(
  const number_t input[INPUT_SAMPLES][INPUT_CHANNELS],                    // IN
  const number_t kernel[CONV_FILTERS][CONV_KERNEL_SIZE][INPUT_CHANNELS],  // IN

  const number_t bias[CONV_FILTERS],						                          // IN

  number_t output[CONV_OUTSAMPLES][CONV_FILTERS]);                       // OUT
#endif

#undef INPUT_CHANNELS
#undef INPUT_SAMPLES
#undef CONV_FILTERS
#undef CONV_KERNEL_SIZE
#undef CONV_STRIDE
#undef ZEROPADDING_LEFT
#undef ZEROPADDING_RIGHT
#undef CONV_OUTSAMPLES

#endif//_CNN__0_H_
/**
  ******************************************************************************
  * @file    conv.cc
  * @author  Pierre-Emmanuel Novac <penovac@unice.fr>, LEAT, CNRS, Université Côte d'Azur, France
  * @version V2.0
  * @date    24 march 2020
  * @brief   Template generating plain C code for the implementation of Convolutional Neural Networks on MCU
  */

#ifndef SINGLE_FILE
#include "cnn__0.h"
#include "number.h"
#endif

#ifdef WITH_CMSIS_NN
#include "arm_nnfunctions.h"
#elif defined(WITH_NMSIS_NN)
#include "riscv_nnfunctions.h"
#endif

#define INPUT_CHANNELS      3
#define INPUT_SAMPLES       40
#define CONV_FILTERS        8
#define CONV_KERNEL_SIZE    3
#define CONV_STRIDE         1
#define CONV_GROUPS         1
#define CHANNELS_PER_GROUP  (INPUT_CHANNELS / CONV_GROUPS)
#define FILTERS_PER_GROUP   (CONV_FILTERS / CONV_GROUPS)

#define ZEROPADDING_LEFT    0
#define ZEROPADDING_RIGHT   0

#define CONV_OUTSAMPLES     ( ( (INPUT_SAMPLES - CONV_KERNEL_SIZE + ZEROPADDING_LEFT + ZEROPADDING_RIGHT) / CONV_STRIDE ) + 1 )

#define ACTIVATION_RELU

// For fixed point quantization
#define WEIGHTS_SCALE_FACTOR 10
#define BIASES_SCALE_FACTOR 10
#define TMP_SCALE_FACTOR 10
#define INPUT_SCALE_FACTOR 10
#define OUTPUT_SCALE_FACTOR 10
#define OUTPUT_ROUND_MODE ROUND_MODE_FLOOR
#define NUMBER_T int16_t
#define LONG_NUMBER_T int32_t


static inline void cnn__0(
  const NUMBER_T input[INPUT_SAMPLES][INPUT_CHANNELS],                    // IN
  const NUMBER_T kernel[CONV_FILTERS][CONV_KERNEL_SIZE][INPUT_CHANNELS / CONV_GROUPS],  // IN

  const NUMBER_T bias[CONV_FILTERS],						                          // IN

  NUMBER_T output[CONV_OUTSAMPLES][CONV_FILTERS]) {                       // OUT

#if !defined(WITH_CMSIS_NN) && !defined(WITH_NMSIS_NN)
  unsigned short pos_x, z, k; 	// loop indexes for output volume
  unsigned short x;
  int input_x;
  LONG_NUMBER_T output_acc;

  for (pos_x = 0; pos_x < CONV_OUTSAMPLES; pos_x++) { 
    for (k = 0; k < CONV_FILTERS; k++) { 
      output_acc = 0;

      for (x = 0; x < CONV_KERNEL_SIZE; x++) {
        input_x = pos_x * CONV_STRIDE - ZEROPADDING_LEFT + x;

        if (input_x >= 0 && input_x < INPUT_SAMPLES) { // ZeroPadding1D
          for (z = 0; z < INPUT_CHANNELS / CONV_GROUPS; z++) {
            output_acc += (LONG_NUMBER_T)input[input_x][z + (k / FILTERS_PER_GROUP) * CHANNELS_PER_GROUP] * (LONG_NUMBER_T)kernel[k][x][z];
          }
        }
      }

    // Scale for possible additional precision of bias
    output_acc = scale(NUMBER_T, output_acc, WEIGHTS_SCALE_FACTOR - TMP_SCALE_FACTOR, OUTPUT_ROUND_MODE);

    // Scale bias to match accumulator
    output_acc += scale(NUMBER_T, (LONG_NUMBER_T)bias[k], BIASES_SCALE_FACTOR - TMP_SCALE_FACTOR - INPUT_SCALE_FACTOR, OUTPUT_ROUND_MODE);

      
#ifdef ACTIVATION_LINEAR
      output[pos_x][k] = scale_and_clamp_to(NUMBER_T, output_acc, INPUT_SCALE_FACTOR + TMP_SCALE_FACTOR - OUTPUT_SCALE_FACTOR, OUTPUT_ROUND_MODE);
#elif defined(ACTIVATION_RELU) || defined(ACTIVATION_RELU6)
      // Activation function: ReLU
      if (output_acc < 0) {
        output[pos_x][k] = 0;
      } else {
#if defined(ACTIVATION_RELU6)
        if (output_acc > scale(NUMBER_T, 6, -(INPUT_SCALE_FACTOR + TMP_SCALE_FACTOR), OUTPUT_ROUND_MODE)) {
          output_acc = scale(NUMBER_T, 6, -(INPUT_SCALE_FACTOR + TMP_SCALE_FACTOR), OUTPUT_ROUND_MODE);
        }
#endif
        output[pos_x][k] = scale_and_clamp_to(NUMBER_T, output_acc, INPUT_SCALE_FACTOR + TMP_SCALE_FACTOR - OUTPUT_SCALE_FACTOR, OUTPUT_ROUND_MODE);
      }
#else
#error "Unsupported activation function"
#endif
    }
  }

#else

#if BIASES_SCALE_FACTOR > WEIGHTS_SCALE_FACTOR
#error "CMSIS-NN does not support BIASES_SCALE_FACTOR larger than WEIGHTS_SCALE_FACTOR"
#endif

  static q15_t bufferA[2*INPUT_CHANNELS*CONV_KERNEL_SIZE];
#if INPUT_CHANNELS % 2 == 0 && CONV_FILTERS % 2 == 0 && CONV_OUTSAMPLES % 2 == 0
#ifdef WITH_CMSIS_NN
  arm_convolve_HWC_q15_fast_nonsquare(
#elif defined(WITH_NMSIS_NN)
  riscv_convolve_HWC_q15_fast_nonsquare(
#endif
#else
#ifdef WITH_CMSIS_NN
  arm_convolve_HWC_q15_basic_nonsquare(
#elif defined(WITH_NMSIS_NN)
  riscv_convolve_HWC_q15_basic_nonsquare(
#endif
#endif
                                      (q15_t*)input, //Im_in
                                      INPUT_SAMPLES, //dim_im_in_x
                                      1, //dim_im_in_y
                                      INPUT_CHANNELS, //ch_im_in
                                      (q15_t*)kernel, //wt
                                      CONV_FILTERS, //ch_im_out
                                      CONV_KERNEL_SIZE, //dim_kernel_x
                                      1, //dim_kernel_y
                                      ZEROPADDING_LEFT, //padding_x, left and right must be equal
                                      0, //padding_y
                                      CONV_STRIDE, //stride_x
                                      1, //stride_y
                                      (q15_t*)bias, //bias
                                      INPUT_SCALE_FACTOR + WEIGHTS_SCALE_FACTOR - BIASES_SCALE_FACTOR, //bias_shift
                                      INPUT_SCALE_FACTOR + WEIGHTS_SCALE_FACTOR - OUTPUT_SCALE_FACTOR, //out_shift
                                      (q15_t*)output, //Im_out
                                      CONV_OUTSAMPLES, //dim_im_out_x
                                      1, //dim_im_out_y
                                      bufferA, //bufferA
                                      NULL //bufferB, unused
                                      );
#ifdef ACTIVATION_RELU
#ifdef WITH_CMSIS_NN
  arm_relu_q15((q15_t*)output, CONV_FILTERS * CONV_OUTSAMPLES);
#elif defined(WITH_NMSIS_NN)
  riscv_relu_q15((q15_t*)output, CONV_FILTERS * CONV_OUTSAMPLES);
#endif
#elif !defined(ACTIVATION_LINEAR)
#error "Unsupported activation with CMSIS-NN"
#endif


#endif
}

#undef INPUT_CHANNELS
#undef INPUT_SAMPLES
#undef CONV_FILTERS
#undef CONV_KERNEL_SIZE
#undef CONV_STRIDE
#undef CONV_GROUPS
#undef CHANNELS_PER_GROUP
#undef FILTERS_PER_GROUP
#undef ZEROPADDING_LEFT
#undef ZEROPADDING_RIGHT
#undef CONV_OUTSAMPLES
#undef ACTIVATION_RELU
#undef WEIGHTS_SCALE_FACTOR
#undef BIASES_SCALE_FACTOR
#undef TMP_SCALE_FACTOR
#undef INPUT_SCALE_FACTOR
#undef OUTPUT_SCALE_FACTOR
#undef NUMBER_T
#undef LONG_NUMBER_T
/**
  ******************************************************************************
  * @file    weights/conv1d.cc
  * @author  Pierre-Emmanuel Novac <penovac@unice.fr>, LEAT, CNRS, Université Côte d'Azur, France
  * @version 1.0.0
  * @date    24 march 2020
  * @brief   Template generating plain C code for the implementation of Convolutional Neural Networks on MCU
  */

#include <stdint.h>

#define INPUT_CHANNELS    3
#define CONV_FILTERS      8
#define CONV_KERNEL_SIZE  3
#define CONV_GROUPS       1


const int16_t  cnn__0_bias[CONV_FILTERS] = {483, 42, -41, -18, 98, 322, 391, 569}
;

const int16_t  cnn__0_kernel[CONV_FILTERS][CONV_KERNEL_SIZE][INPUT_CHANNELS / CONV_GROUPS] = {{{551, 337, -107}
, {581, -105, 447}
, {223, 128, 561}
}
, {{-578, -79, 280}
, {498, -272, 585}
, {363, -92, 365}
}
, {{-382, -177, -562}
, {-150, -389, -147}
, {-435, -54, 177}
}
, {{-452, 127, 274}
, {-235, -515, 261}
, {-595, 39, 537}
}
, {{168, -433, 452}
, {474, -252, 622}
, {324, -462, 502}
}
, {{-456, 21, -383}
, {38, -410, -540}
, {53, -558, 407}
}
, {{371, -122, -225}
, {398, 203, -509}
, {362, -615, -189}
}
, {{-358, 83, 88}
, {-132, -418, 593}
, {-301, -424, 393}
}
}
;

#undef INPUT_CHANNELS
#undef CONV_FILTERS
#undef CONV_KERNEL_SIZE
#undef CONV_GROUPS
/**
  ******************************************************************************
  * @file    flatten.hh
  * @author  Pierre-Emmanuel Novac <penovac@unice.fr>, LEAT, CNRS, Université Côte d'Azur, France
  * @version V2.0
  * @date    24 january 2023
  * @brief   Template generating plain C code for the implementation of Convolutional Neural Networks on MCU
  */

#ifndef _CNN__2_H_
#define _CNN__2_H_

#ifndef SINGLE_FILE
#include "number.h"
#endif

#define OUTPUT_DIM 304

typedef int16_t cnn__2_output_type[OUTPUT_DIM];

#if 0
void cnn__2(
  const number_t input[38][8], 			      // IN
	number_t output[OUTPUT_DIM]); 			                // OUT
#endif

#undef OUTPUT_DIM

#endif//_CNN__2_H_
/**
  ******************************************************************************
  * @file    flatten.cc
  * @author  Pierre-Emmanuel Novac <penovac@unice.fr>, LEAT, CNRS, Université Côte d'Azur, France
  * @version 2.0.0
  * @date    26 november 2021
  * @brief   Template generating plain C code for the implementation of Convolutional Neural Networks on MCU
  */

#ifndef SINGLE_FILE
#include "cnn__2.h"
#include "number.h"
#endif

#define OUTPUT_DIM 304

#define NUMBER_T int16_t
#define LONG_NUMBER_T int32_t

static inline void cnn__2(
  const NUMBER_T input[38][8], 			      // IN
	NUMBER_T output[OUTPUT_DIM]) {			                // OUT

  NUMBER_T *input_flat = (NUMBER_T *)input;

  // Copy data from input to output only if input and output don't point to the same memory address already
  if (input_flat != output) {
    for (size_t i = 0; i < OUTPUT_DIM; i++) {
      output[i] = input_flat[i];
    }
  }
}

#undef OUTPUT_DIM
#undef NUMBER_T
#undef LONG_NUMBER_T
/**
  ******************************************************************************
  * @file    fc.hh
  * @author  Pierre-Emmanuel Novac <penovac@unice.fr>, LEAT, CNRS, Université Côte d'Azur, France
  * @version V2.0
  * @date    24 january 2023
  * @brief   Template generating plain C code for the implementation of Convolutional Neural Networks on MCU
  */

#ifndef _CNN__3_H_
#define _CNN__3_H_

#ifndef SINGLE_FILE
#include "number.h"
#include <stdint.h>
#endif

#define INPUT_SAMPLES 304
#define FC_UNITS 5

typedef int16_t cnn__3_output_type[FC_UNITS];

#if 0
void cnn__3(
  const number_t input[INPUT_SAMPLES], 			      // IN
	const number_t kernel[FC_UNITS][INPUT_SAMPLES],  // IN

	const number_t bias[FC_UNITS],			              // IN

	number_t output[FC_UNITS]); 			                // OUT
#endif

#undef INPUT_SAMPLES
#undef FC_UNITS

#endif//_CNN__3_H_
/**
  ******************************************************************************
  * @file    fc.cc
  * @author  Pierre-Emmanuel Novac <penovac@unice.fr>, LEAT, CNRS, Université Côte d'Azur, France
  * @version 1.0.0
  * @date    24 march 2020
  * @brief   Template generating plain C code for the implementation of Convolutional Neural Networks on MCU
  */

#ifndef SINGLE_FILE
#include "cnn__3.h"
#include "number.h"
#endif

#ifdef WITH_CMSIS_NN
#include "arm_nnfunctions.h"
#elif defined(WITH_NMSIS_NN)
#include "riscv_nnfunctions.h"
#endif

#define INPUT_SAMPLES 304
#define FC_UNITS 5
#define ACTIVATION_LINEAR

// For fixed point quantization
#define WEIGHTS_SCALE_FACTOR 10
#define BIASES_SCALE_FACTOR 10
#define TMP_SCALE_FACTOR 10
#define INPUT_SCALE_FACTOR 10
#define OUTPUT_SCALE_FACTOR 10
#define OUTPUT_ROUND_MODE ROUND_MODE_FLOOR
#define NUMBER_T int16_t
#define LONG_NUMBER_T int32_t


static inline void cnn__3(
  const NUMBER_T input[INPUT_SAMPLES], 			      // IN
	const NUMBER_T kernel[FC_UNITS][INPUT_SAMPLES],  // IN

	const NUMBER_T bias[FC_UNITS],			              // IN

	NUMBER_T output[FC_UNITS]) {			                // OUT

#if !defined(WITH_CMSIS_NN) && !defined(WITH_NMSIS_NN)
  unsigned short k, z; 
  LONG_NUMBER_T output_acc;

  for (k = 0; k < FC_UNITS; k++) { 
    output_acc = 0;
    for (z = 0; z < INPUT_SAMPLES; z++) 
      output_acc = output_acc + ((LONG_NUMBER_T)kernel[k][z] * (LONG_NUMBER_T)input[z]);

    output_acc = scale(NUMBER_T, output_acc, WEIGHTS_SCALE_FACTOR - TMP_SCALE_FACTOR, OUTPUT_ROUND_MODE);

    output_acc += scale(NUMBER_T, (LONG_NUMBER_T)bias[k], BIASES_SCALE_FACTOR - TMP_SCALE_FACTOR - INPUT_SCALE_FACTOR, OUTPUT_ROUND_MODE);


    // Activation function
#ifdef ACTIVATION_LINEAR
    // Linear (MEANS NONE)
    output[k] = scale_and_clamp_to(NUMBER_T, output_acc, INPUT_SCALE_FACTOR + TMP_SCALE_FACTOR - OUTPUT_SCALE_FACTOR, OUTPUT_ROUND_MODE);
#elif defined(ACTIVATION_RELU) || defined(ACTIVATION_RELU6)
    // ReLU
    if (output_acc < 0) {
      output[k] = 0;
    } else {
#if defined(ACTIVATION_RELU6)
      if (output_acc > scale(NUMBER_T, 6, -(INPUT_SCALE_FACTOR + TMP_SCALE_FACTOR), OUTPUT_ROUND_MODE)) {
        output_acc = scale(NUMBER_T, 6, -(INPUT_SCALE_FACTOR + TMP_SCALE_FACTOR), OUTPUT_ROUND_MODE);
      }
#endif
      output[k] = scale_and_clamp_to(NUMBER_T, output_acc, INPUT_SCALE_FACTOR + TMP_SCALE_FACTOR - OUTPUT_SCALE_FACTOR, OUTPUT_ROUND_MODE);
    }
#else
#error "Unsupported activation function"
#endif
  }
#else

#if BIASES_SCALE_FACTOR > WEIGHTS_SCALE_FACTOR
#error "CMSIS-NN does not support BIASES_SCALE_FACTOR larger than WEIGHTS_SCALE_FACTOR"
#endif

  static q15_t bufferA[INPUT_SAMPLES];
#ifdef WITH_CMSIS_NN
  arm_fully_connected_q15(
#elif defined(WITH_NMSIS_NN)
  riscv_fully_connected_q15(
#endif
                             (q15_t*)input,
                             (q15_t*)kernel,
                             INPUT_SAMPLES,
                             FC_UNITS,
                             INPUT_SCALE_FACTOR + WEIGHTS_SCALE_FACTOR - BIASES_SCALE_FACTOR,
                             INPUT_SCALE_FACTOR + WEIGHTS_SCALE_FACTOR - OUTPUT_SCALE_FACTOR,
                             (q15_t*)bias,
                             (q15_t*)output,
                             (q15_t*)bufferA);
#ifdef ACTIVATION_RELU
#ifdef WITH_CMSIS_NN
  arm_relu_q15((q15_t*)output, FC_UNITS);
#elif defined(WITH_NMSIS_NN)
  riscv_relu_q15((q15_t*)output, FC_UNITS);
#endif
#elif !defined(ACTIVATION_LINEAR)
#error "Unsupported activation with CMSIS-NN"
#endif


#endif
}

#undef INPUT_SAMPLES
#undef FC_UNITS
#undef ACTIVATION_LINEAR
#undef WEIGHTS_SCALE_FACTOR
#undef BIASES_SCALE_FACTOR
#undef TMP_SCALE_FACTOR
#undef INPUT_SCALE_FACTOR
#undef OUTPUT_SCALE_FACTOR
#undef NUMBER_T
#undef LONG_NUMBER_T
/**
  ******************************************************************************
  * @file    weights/fc.cc
  * @author  Pierre-Emmanuel Novac <penovac@unice.fr>, LEAT, CNRS, Université Côte d'Azur, France
  * @version 1.0.0
  * @date    24 march 2020
  * @brief   Template generating plain C code for the implementation of Convolutional Neural Networks on MCU
  */

#include <stdint.h>

#define INPUT_SAMPLES 304
#define FC_UNITS 5


const int16_t cnn__3_bias[FC_UNITS] = {72, 307, -257, 160, 22}
;

const int16_t cnn__3_kernel[FC_UNITS][INPUT_SAMPLES] = {{-211, -713, 654, 121, -466, 236, 94, 195, -217, -684, 598, 185, -451, 163, 57, 133, -165, -707, 443, 243, -467, 256, -122, 146, -256, -658, 458, 241, -459, 273, -203, 218, -200, -221, 464, 289, -477, 289, -295, 238, -250, -225, 513, 332, -345, 233, -238, 273, -200, -193, 478, 262, -247, 207, -200, 305, -269, -165, 313, 288, -232, 269, -212, 305, -224, 34, -492, 212, -73, 284, 226, 176, -123, -126, -415, -262, -89, 167, 325, -134, 145, 134, -466, -301, 8, 166, 262, -209, 240, -280, -349, -296, -247, -40, 277, -266, 276, -220, -239, -276, -235, -153, 222, -303, 268, -289, -223, -256, -310, -314, 252, -222, 170, -421, -216, -226, -383, -270, 355, -288, 160, -325, -267, -218, -327, -239, 38, -272, 160, -309, -228, -202, -302, -277, -234, -282, -92, -301, -283, -208, -223, -161, -314, -224, -208, -305, -310, -230, -271, -161, -336, -48, -287, -300, -25, 121, -289, -250, -349, 240, -261, -229, -301, 374, -257, -250, -322, 250, -210, -263, -248, 221, -271, -228, -293, 199, -185, -100, -339, 119, -256, 134, -235, 185, -49, 439, -415, -84, -155, 142, -261, 248, 41, 565, -362, -107, 417, 195, -314, 304, 92, 405, -441, -200, 340, 134, -280, 287, 128, -88, -391, -174, 395, 134, -50, 223, 116, -76, -379, -42, 255, 198, -139, 252, -39, -74, -258, -201, 234, 128, -168, 217, -72, 185, -225, -182, 168, 205, 217, 199, 200, 93, -188, -392, 258, 194, 241, 164, 169, -104, -213, -288, 136, 139, 281, -26, 142, -182, -281, -266, 179, 139, 279, -67, 76, -633, -312, -311, 152, 82, 255, -163, 73, -708, 18, -325, -527, 77, 210, -9, 47, -779, -160, -305, -470, 129, 166, -25, 46, -779, -48, -153, -478, 140, 154, 88, -25, -803, 204, 345, -506, 192, 125, 169}
, {326, -50, -904, -420, -188, 255, 263, 330, 355, 314, -924, -445, -64, 196, 366, 253, 255, 89, -803, -393, -118, 209, 332, 344, 276, -161, -588, -329, -69, 264, 311, 301, 331, -200, -473, -337, -222, 239, 296, 300, 283, -243, -550, -301, -221, 135, 154, 295, 157, -219, -529, -299, -278, -142, 59, 186, -94, -223, -316, -278, -309, -135, -71, 186, -229, -431, 332, -191, -333, -85, -240, 225, -253, -346, 175, -121, -421, 120, -287, 317, -251, -495, 135, -159, -400, 107, -354, 128, -339, -370, -208, -297, -345, 322, -346, 184, -363, -416, -322, -335, -338, 291, -321, 129, -273, -374, -357, -360, -384, 347, -362, 248, -227, -465, -387, -304, -382, -33, -320, 192, -326, -321, -157, -375, -315, -124, -299, -241, -114, -336, -363, -351, -275, -146, -332, -234, 33, -409, -406, -348, -209, -172, -287, -291, 253, -400, -242, -235, -258, 195, 269, -252, 301, -236, -673, -380, -255, -33, 247, -252, 278, 107, -464, -345, -76, -210, 240, -140, 257, 90, -384, -354, -15, -159, 299, -158, 228, 429, -444, -304, 107, 101, 232, 36, 231, -564, -298, -234, 37, -11, 290, -238, 253, -572, -281, -239, -392, 265, 309, 7, 142, -402, -78, -167, -355, 355, 55, 236, -260, -361, -106, -147, -393, 305, -146, 193, -140, -343, -285, -316, -513, 333, -197, 254, -33, -272, -328, -240, -463, 74, -162, 190, -76, -465, -307, -371, -436, 168, -193, 245, -5, -401, -271, -313, -439, 244, -133, 310, -60, -331, -46, -321, -416, 121, -175, 285, 14, 88, 204, -216, -446, 222, -234, 255, 239, 600, 63, -279, -308, 208, -14, 317, 245, 668, -662, -294, 291, 239, 299, 274, 263, -201, -568, -286, 314, 296, 310, 348, 297, 395, -497, -155, 363, 285, 286, 250, 267, 278, -589, -398, 391, 200, 279, 277}
, {-63, 81, -656, -659, -244, -165, -100, -175, -11, 163, -638, -189, -307, -214, -58, -264, 35, 137, -361, -227, -286, -178, -73, -251, 107, 190, -577, -258, -271, -182, 18, -232, 117, 229, -326, -198, 164, -202, 68, -161, 204, 122, -272, -185, 160, -182, 163, -202, 164, 114, -448, -151, 181, -149, 117, -253, 178, 209, -837, -280, 163, -65, 145, -211, 166, 233, 184, 193, 199, -82, 177, -255, 114, 234, 192, 226, 245, -229, 71, -163, -142, -162, 241, 211, 209, -264, -194, -93, -122, -256, 220, 211, -216, -143, -148, 30, -141, -180, 170, 209, -264, 184, -217, 120, -211, -95, 165, 166, -184, 155, -202, 115, -210, -187, 258, 225, -228, -77, -129, 120, -232, -226, 174, 256, -198, -172, -211, -211, -168, -224, -122, -164, -170, -132, -242, -158, -248, 226, -191, -132, -183, -113, 28, -159, 25, -238, -212, -171, -26, 76, 119, -173, 138, -195, -563, -162, 161, 49, 97, -217, 45, -131, 183, -130, 173, -26, 54, -137, 65, -204, 189, 188, 133, -105, 35, -110, -93, -233, 210, 185, 272, -145, -188, 62, -145, -235, 257, 191, 256, -148, -209, 169, -137, -544, 212, 223, 86, -124, -244, 207, -225, 246, 309, 155, -178, -189, -212, 131, -110, 224, 212, 219, -148, -153, -218, 71, -102, 214, 322, 191, 251, -194, -207, -221, 227, 262, 331, 268, 217, -143, 94, -181, 121, 164, 227, 253, 160, -202, 173, -156, 142, 225, -169, -323, 190, -218, 111, -264, 145, 281, -236, -263, 269, -252, 111, -214, 146, 181, -324, -267, 253, -262, 107, -249, 184, -784, -710, -189, 274, -151, 149, -201, 146, -925, -763, -289, 205, -153, -14, -187, 130, -856, -332, -210, -648, -176, -115, -223, 46, 16, -492, -225, -459, -146, -41, -217, 91, 38, -492, -503, -494, -227, -61, -185}
, {-178, -240, -736, 259, -304, 78, -183, 67, -202, -645, -526, -170, -316, -6, -61, -55, -67, -530, -361, -234, -312, -24, 33, -36, -54, -446, -456, -177, -327, -116, 0, -63, 32, -171, -334, -237, -295, -223, 86, -174, 11, -102, -377, -256, -218, -228, -81, -116, -33, -121, -309, -219, -244, -183, -35, -88, -104, -199, -341, -172, -167, -143, -62, -110, 56, -177, -329, -278, -216, -187, -121, -144, 128, -170, -225, -191, -239, -142, -219, -55, 126, -376, -297, -222, -301, -160, -213, -174, -42, -193, -217, -148, -255, -273, -226, -279, -270, -231, -226, -159, -183, -257, -183, -214, -246, -217, 91, -175, -193, -252, -50, -194, -209, -257, 73, -245, -281, 215, 286, -235, 221, 310, 205, 246, 155, 185, 194, 227, 176, 231, 239, 220, 255, 195, 214, 152, 180, 72, 285, 177, 256, 195, -82, 258, 197, 271, 337, 291, 272, 227, -201, 286, -255, 192, -798, 229, 274, 203, -163, 274, -264, 284, -659, 244, 183, 169, -255, 265, -228, 226, -310, 315, 291, -76, -244, -54, -212, -301, -202, -169, 213, -226, -257, -222, -217, 298, -189, -165, 240, -254, 23, -207, 116, -345, -252, -238, -282, -204, 204, -215, 216, -392, -241, -124, -252, -232, 216, -254, 245, -219, -164, -188, -234, -187, 163, -269, 250, -207, -276, -263, -275, -186, 221, -188, 176, -191, -324, -186, -233, -153, 212, -173, 229, -223, -232, -279, -216, -265, 192, -74, 166, -227, -231, -197, -153, -126, -36, 150, 28, -155, -242, -191, -166, -137, -177, 177, -3, 316, -407, -278, -176, 21, -131, 227, -18, 393, -585, -275, -191, 77, -130, 203, 100, 389, -715, -234, -65, -29, -168, 185, 130, 333, -438, -247, -157, -251, -44, 45, 202, 128, -680, -106, -244, -117, 77, 99, 175, 187, -665, 161, -267, -120, 55, 155}
, {-119, 137, 707, 345, 202, 188, -178, 168, -75, -114, 516, 139, 177, 169, -252, 100, -27, 157, 181, -120, 196, 102, -231, 85, 71, 52, 86, -225, 157, 137, -109, 61, 68, -118, -144, -252, 126, -83, -99, 44, 118, -198, -238, -246, 56, -129, 4, 42, 153, -167, -198, -290, -29, -156, 24, 13, 199, -183, -772, -337, -17, -224, 54, -19, 194, -87, -495, -427, 120, -314, -85, 3, 293, -110, -389, 215, 170, -226, 9, 53, 282, 345, -259, 243, 222, 38, -175, 204, 216, 278, -132, 360, 276, 33, -298, 218, 241, 270, 17, 216, 241, -247, -300, 298, 207, 365, -24, 294, 318, 143, -107, 274, 171, 308, -23, 336, 314, -258, -315, 242, -97, 319, -348, 166, 293, -263, -181, 230, -212, 297, -146, 308, 288, -190, -138, 78, -180, 298, -75, 294, 209, -59, 342, 69, -102, 332, -345, -276, 48, -258, 276, -286, -246, 281, 600, -313, -137, -97, 332, -282, -22, -309, 523, -199, -215, 281, 303, -331, 21, -367, 322, -209, -315, 267, 290, -279, -271, -453, 177, -222, -361, 270, 285, -265, -189, -199, -97, -119, -403, 278, 217, -222, -161, -244, 185, -239, -413, 182, 142, -242, 78, -286, -186, -177, -193, 83, 136, -256, -146, -305, -283, -184, -281, -244, 58, -247, -289, -229, -189, -199, -270, -180, 3, -227, -315, -293, 252, -251, -283, 9, -86, -190, -298, -221, 320, 207, -246, 26, -219, 34, -214, -239, 241, 274, -277, 59, -182, 80, -188, -331, 160, 306, -311, 212, -212, 103, -294, -608, -127, 234, -369, 191, -261, 154, -233, -606, 119, 206, -432, 213, -290, 73, -305, -595, 652, 222, -530, 269, -303, 119, -265, 502, 539, 265, -289, 234, -303, 101, -208, -334, 520, 202, -241, 230, -229, 64, -209, -301, 656, 231, -239, 253, -195, 110}
}
;

#undef INPUT_SAMPLES
#undef FC_UNITS
/**
  ******************************************************************************
  * @file    model.hh
  * @author  Pierre-Emmanuel Novac <penovac@unice.fr>, LEAT, CNRS, Université Côte d'Azur, France
  * @version 1.0.0
  * @date    08 july 2020
  * @brief   Template generating plain C code for the implementation of Convolutional Neural Networks on MCU
  */


#ifdef __cplusplus
extern "C" {
#endif

#ifndef __MODEL_H__
#define __MODEL_H__

#ifndef SINGLE_FILE
#include "number.h"

 // InputLayer is excluded
#include "cnn__0.h" // InputLayer is excluded
#include "cnn__2.h" // InputLayer is excluded
#include "cnn__3.h"
#endif

#define MODEL_NAME cnn


#define MODEL_INPUT_DIM_0 40
#define MODEL_INPUT_DIM_1 3
#define MODEL_INPUT_DIMS 40 * 3

#define MODEL_OUTPUT_SAMPLES 5

#define MODEL_INPUT_SCALE_FACTOR 10 // scale factor of InputLayer
#define MODEL_INPUT_ROUND_MODE ROUND_MODE_FLOOR
#define MODEL_INPUT_NUMBER_T int16_t
#define MODEL_INPUT_LONG_NUMBER_T int32_t

#define MODEL_OUTPUT_SCALE_FACTOR 10 // scale factor of last layer
#define MODEL_OUTPUT_ROUND_MODE ROUND_MODE_FLOOR
#define MODEL_OUTPUT_NUMBER_T int16_t
#define MODEL_OUTPUT_LONG_NUMBER_T int32_t

// node 0 is InputLayer so use its output shape as input shape of the model
// typedef  input_t[40][3];
typedef int16_t input_t[40][3];
typedef cnn__3_output_type output_t;


void cnn(
  const input_t input,
  output_t output);

void reset(void);

#endif//__MODEL_H__


#ifdef __cplusplus
} // extern "C"
#endif


/**
  ******************************************************************************
  * @file    model.cc
  * @author  Pierre-Emmanuel Novac <penovac@unice.fr>, LEAT, CNRS, Université Côte d'Azur, France
  * @version 1.0.0
  * @date    24 march 2020
  * @brief   Template generating plain C code for the implementation of Convolutional Neural Networks on MCU
  */

#ifdef __cplusplus
extern "C" {
#endif

#ifndef SINGLE_FILE
#include "number.h"
#include "model.h"
// #include <chrono>
 // InputLayer is excluded
#include "cnn__0.c"
#include "weights/cnn__0.c" // InputLayer is excluded
#include "cnn__2.c" // InputLayer is excluded
#include "cnn__3.c"
#include "weights/cnn__3.c"
#endif

void cnn(
  const input_t input,
  cnn__3_output_type cnn__3_output) {
  
  // Output array allocation
  static union {
    cnn__0_output_type cnn__0_output;
    cnn__2_output_type cnn__2_output;
  } activations1;


// Model layers call chain 
  
  
  cnn__0( // Model input is passed as model parameter
    input,
    cnn__0_kernel,
    cnn__0_bias,
    activations1.cnn__0_output
    );

  
  
  
  cnn__2(
    activations1.cnn__0_output,
    activations1.cnn__2_output
    );

  
  
  
  cnn__3(
    activations1.cnn__2_output,
    cnn__3_kernel,
    cnn__3_bias,// Last layer uses output passed as model parameter
    cnn__3_output
    );

  

}

#ifdef __cplusplus
} // extern "C"
#endif
