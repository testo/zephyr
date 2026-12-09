.. _sensor-read-and-decode:

Read and Decode
###############

The quickly stabilizing APIs for reading sensor data are:

* :c:func:`sensor_read`
* :c:func:`sensor_read_async_mempool`
* :c:func:`sensor_get_decoder`
* :c:func:`sensor_decode`

Benefits over :ref:`sensor-fetch-and-get`
*********************************************************

These APIs allow for a wider usage of sensors, sensor types, and data flows with
sensors. These are the future looking APIs in Zephyr and solve many issues
that have been run into with :ref:`sensor-fetch-and-get`.

:c:func:`sensor_read` and similar functions acquire sensor encoded data into
a buffer provided by the caller. Decode (:c:func:`sensor_decode`) then
decodes the sensor specific encoded data into fixed point :c:type:`q31_t` values
as vectors per channel. This allows further processing using fixed point DSP
functions that work on vectors of data to be done (e.g. low-pass filters, FFT,
fusion, etc).

Reading is by default asynchronous in its implementation and takes advantage of
:ref:`rtio` to enable chaining asynchronous requests, or starting requests
against many sensors simultaneously from a single call context.

This enables incredibly useful code flows when working with sensors such as:

* Obtaining the raw sensor data, decoding never, later, or on a separate
  processor (e.g. a phone).
* Starting a read for sensors directly from an interrupt handler. No dedicated
  thread needed saving precious stack space. No work queue needed introducing
  variable latency. Starting a read for multiple sensors simultaneously from a
  single call context (interrupt/thread/work queue).
* Requesting multiple reads to the same device for Ping-Pong (double buffering)
  setups.
* Creating entire pipelines of data flow from sensors allowing for software
  defined virtual sensors (:ref:`sensing`) all from a single thread with DAG
  process ordering.
* Potentially pre-programming DMAs to trigger on GPIO events, leaving the CPU
  entirely out of the loop in handling sensor events like FIFO watermarks.

Additionally, other shortcomings of :ref:`sensor-fetch-and-get` related to memory
and trigger handling are solved.

* Triggers result in enqueued events, not callbacks.
* Triggers can be setup to automatically fetch data. Potentially
  enabling pre-programmed DMA transfers on GPIO interrupts.
* Far less likely triggers are missed due to long held interrupt masks from
  callbacks and context swapping.
* Sensor FIFOs supported by wiring up FIFO triggers to read data into
  mempool allocated buffers.
* All sensor processing can be done in user mode (memory protected) threads.
* Multiple sensor channels of the same type are better supported.

.. note::
   For `Read and Decode`_ benefits to be fully realized requires
   :ref:`rtio` compliant communication access to the sensor. Typically this means
   an :ref:`rtio` enabled bus driver for SPI or I2C.

Polling Read
************

Polling reads with `Read and Decode`_ can be accomplished by instantiating a
polling I/O device (akin to a file descriptor) for the sensor with the desired
channels to poll. Requesting either blocking or non-blocking reads, then
optionally decoding the data into fixed point values.

Polling a temperature sensor and printing its readout is likely the simplest
sample to show how this all works.

.. literalinclude:: temp_polling.c
   :language: c

Polling Read with Multiple Sensors
**********************************

One of the benefits of Read and Decode is the ability to concurrently read many
sensors with many channels in one thread. Effectively read requests are started
asynchronously for all sensors and their channels. When each read completes we
then decode the sensor data. Examples speak loudly and so a sample showing how
this might work with multiple temperature sensors with multiple temperature
channels:

.. literalinclude:: multiple_temp_polling.c
   :language: c

Measurement Status
******************

Decoded data carries only values. A sensor that reports whether a value can be
trusted, for example with a data valid bit, a range flag or a fault bit, passes
this on through its decoder as a bitmask of :c:enum:`sensor_status` flags per
frame of a channel.

* :c:func:`sensor_decoder_get_buffer_status` combines the status of all frames
  of a channel. Use it if one answer for the whole buffer is sufficient.
* :c:func:`sensor_decoder_get_status` reports the status frame by frame. Its
  frame iterator works like the one of the decode function, so an application
  advances both in step to pair every value with its status.

.. code-block:: c

   struct sensor_chan_spec temp_chan = {SENSOR_CHAN_AMBIENT_TEMP, 0};
   uint32_t status;

   rc = sensor_decoder_get_buffer_status(decoder, buf, temp_chan, &status);
   if (rc == 0 && (status & SENSOR_STATUS_INVALID) != 0) {
           /* Discard the temperature values of this buffer */
   }

The following rules apply:

* The status is optional for a decoder. Both functions return ``-ENOTSUP`` if
  the decoder does not report one. This means that the status is unknown, not
  that the values are valid.
* A frame with a status is still decoded. The application has to check for
  :c:enumerator:`SENSOR_STATUS_INVALID` before it uses the value.
* :c:enumerator:`SENSOR_STATUS_NOT_READY` and
  :c:enumerator:`SENSOR_STATUS_FAULT` are always reported together with
  :c:enumerator:`SENSOR_STATUS_INVALID`. The range flags
  :c:enumerator:`SENSOR_STATUS_UNDERRANGE` and
  :c:enumerator:`SENSOR_STATUS_OVERRANGE` on their own mean that the value is
  clamped at the range limit but usable.
* Communication errors are not a measurement status. They stay a negative
  result of the read.
* Driver specific conditions use the bits from
  :c:enumerator:`SENSOR_STATUS_PRIV_START` upwards.

Streaming
*********

Handling triggers with `Read and Decode`_ works by setting up a stream I/O device
configuration. A stream specifies the set of triggers to capture and if data
should be captured with the event.



.. literalinclude:: accel_stream.c
   :language: c
