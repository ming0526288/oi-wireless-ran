/*
 * Licensed to the OpenAirInterface (OAI) Software Alliance under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.
 * The OpenAirInterface Software Alliance licenses this file to You under
 * the OAI Public License, Version 1.1  (the "License"); you may not use this file
 * except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.openairinterface.org/?page_id=698
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *-------------------------------------------------------------------------------
 * For more information about the OpenAirInterface (OAI) Software Alliance:
 *      contact@openairinterface.org
 */

#include "shm_td_iq_channel.h"
#include <stdio.h>
#include <sys/mman.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <stdbool.h>
#include <stdatomic.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>
#include "assertions.h"
#include "utils.h"
#include "common/utils/threadPool/thread-pool.h"

#define CIRCULAR_BUFFER_SIZE SHM_TD_IQ_RING_SAMPLES
#define IQ_PAGE_SIZE 1024
#define IQ_PAGE_COUNT (CIRCULAR_BUFFER_SIZE / IQ_PAGE_SIZE)

_Static_assert(CIRCULAR_BUFFER_SIZE % IQ_PAGE_SIZE == 0, "IQ pages must divide the ring size");

typedef struct {
  pthread_mutex_t mutex;
  // Zero marks an unwritten page. Each write records its absolute page number plus one.
  uint64_t written_page[IQ_PAGE_COUNT];
  sample_t samples[CIRCULAR_BUFFER_SIZE];
} IQStream;

typedef struct {
  atomic_int magic;
  int num_antennas_tx;
  int num_antennas_rx;
  atomic_uint_fast64_t timestamp;
  pthread_mutex_t mutex;
  pthread_cond_t cond;
  IQStream streams[];
} ShmTDIQChannelData;

typedef struct ShmTDIQChannel_s {
  IQChannelType type;
  ShmTDIQChannelData *data;
  char name[256];
  bool abort;
} ShmTDIQChannel;

static size_t mapped_size(int tx_streams, int rx_streams)
{
  return sizeof(ShmTDIQChannelData) + (tx_streams + rx_streams) * sizeof(IQStream);
}

ShmTDIQChannel *shm_td_iq_channel_create(const char *name, int num_tx_ant, int num_rx_ant)
{
  // Create shared memory segment
  int fd = shm_open(name, O_CREAT | O_EXCL | O_RDWR, S_IRUSR | S_IWUSR);
  AssertFatal(fd != -1, "shm_open failed: %s\n", strerror(errno));
  size_t total_size = mapped_size(num_tx_ant, num_rx_ant);

  // Set the size of the shared memory segment
  int res = ftruncate(fd, total_size);
  AssertFatal(res != -1, "ftruncate failed: %s\n", strerror(errno));

  // Map shared memory segment to address space
  ShmTDIQChannelData *shm_ptr = mmap(NULL, total_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  AssertFatal(shm_ptr != MAP_FAILED, "mmap failed: %s\n", strerror(errno));

  // Initialize shared memory
  memset(shm_ptr, 0, total_size);
  shm_ptr->num_antennas_tx = num_tx_ant;
  shm_ptr->num_antennas_rx = num_rx_ant;
  ShmTDIQChannel *channel = calloc_or_fail(1, sizeof(ShmTDIQChannel));
  strncpy(channel->name, name, sizeof(channel->name) - 1);
  channel->data = shm_ptr;
  channel->type = IQ_CHANNEL_TYPE_SERVER;
  pthread_mutexattr_t mutex_attr;
  pthread_condattr_t cond_attr;
  int ret = pthread_mutexattr_init(&mutex_attr);
  AssertFatal(ret == 0, "pthread_mutexattr_init() failed: errno %d, %s\n", errno, strerror(errno));

  ret = pthread_condattr_init(&cond_attr);
  AssertFatal(ret == 0, "pthread_condattr_init() failed: errno %d, %s\n", errno, strerror(errno));

  ret = pthread_mutexattr_setpshared(&mutex_attr, PTHREAD_PROCESS_SHARED);
  AssertFatal(ret == 0, "pthread_mutexattr_setpshared() failed: errno %d, %s\n", errno, strerror(errno));

  ret = pthread_condattr_setpshared(&cond_attr, PTHREAD_PROCESS_SHARED);
  AssertFatal(ret == 0, "pthread_condattr_setpshared() failed: errno %d, %s\n", errno, strerror(errno));

  ret = pthread_mutex_init(&shm_ptr->mutex, &mutex_attr);
  AssertFatal(ret == 0, "pthread_mutex_init() failed: errno %d, %s\n", errno, strerror(errno));
  ret = pthread_mutexattr_setrobust(&mutex_attr, PTHREAD_MUTEX_ROBUST);
  AssertFatal(ret == 0, "pthread_mutexattr_setrobust() failed: %s\n", strerror(ret));
  for (int i = 0; i < num_tx_ant + num_rx_ant; i++) {
    ret = pthread_mutex_init(&shm_ptr->streams[i].mutex, &mutex_attr);
    AssertFatal(ret == 0, "pthread_mutex_init() for IQ stream %d failed: %s\n", i, strerror(ret));
  }
  pthread_mutexattr_destroy(&mutex_attr);

  ret = pthread_cond_init(&shm_ptr->cond, &cond_attr);
  AssertFatal(ret == 0, "pthread_cond_init() failed: errno %d, %s\n", errno, strerror(errno));
  pthread_condattr_destroy(&cond_attr);

  shm_ptr->magic = SHM_MAGIC_NUMBER;
  close(fd);
  return channel;
}

ShmTDIQChannel *shm_td_iq_channel_connect(const char *name, int timeout_in_seconds)
{
  // Create shared memory segment
  int fd = -1;
  while (timeout_in_seconds > 0 && fd == -1) {
    fd = shm_open(name, O_RDWR, S_IRUSR | S_IWUSR);
    timeout_in_seconds--;
    printf("Waiting for server to create shared memory segment\n");
    sleep(1);
  }
  AssertFatal(fd != -1, "shm_open() failed: errno %d, %s", errno, strerror(errno));

  struct stat buf;
  fstat(fd, &buf);
  size_t total_size = buf.st_size;

  // Map shared memory segment to address space
  ShmTDIQChannelData *shm_ptr = mmap(NULL, total_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  if (shm_ptr == MAP_FAILED) {
    perror("mmap");
    exit(1);
  }

  ShmTDIQChannel *channel = calloc_or_fail(1, sizeof(ShmTDIQChannel));
  channel->data = shm_ptr;
  channel->type = IQ_CHANNEL_TYPE_CLIENT;
  while (shm_ptr->magic != SHM_MAGIC_NUMBER) {
    printf("Waiting for server to initialize shared memory\n");
    sleep(1);
  }
  AssertFatal(total_size == mapped_size(shm_ptr->num_antennas_tx, shm_ptr->num_antennas_rx), "Incompatible IQ channel layout\n");
  close(fd);
  return channel;
}

static IQStream *get_stream(ShmTDIQChannel *channel, bool transmit, int antenna)
{
  ShmTDIQChannelData *data = channel->data;
  const bool downlink = (channel->type == IQ_CHANNEL_TYPE_SERVER) == transmit;
  const int stream_count = downlink ? data->num_antennas_tx : data->num_antennas_rx;
  AssertFatal(antenna >= 0 && antenna < stream_count, "Invalid IQ stream %d of %d\n", antenna, stream_count);
  return &data->streams[antenna + (downlink ? 0 : data->num_antennas_tx)];
}

static void lock_stream(IQStream *stream)
{
  int ret = pthread_mutex_lock(&stream->mutex);
  if (ret == EOWNERDEAD) {
    memset(stream->written_page, 0, sizeof(stream->written_page));
    ret = pthread_mutex_consistent(&stream->mutex);
  }
  AssertFatal(ret == 0, "IQ stream lock failed: %s\n", strerror(ret));
}

IQChannelErrorType shm_td_iq_channel_tx(ShmTDIQChannel *channel,
                                       uint64_t timestamp,
                                       uint64_t num_samples,
                                       int antenna,
                                       const sample_t *iq_data)
{
  IQStream *stream = get_stream(channel, true, antenna);
  lock_stream(stream);
  const uint64_t now = channel->data->timestamp;
  IQChannelErrorType result = CHANNEL_NO_ERROR;
  if (timestamp < now) {
    result = CHANNEL_ERROR_TOO_LATE;
  } else if (timestamp - now >= CIRCULAR_BUFFER_SIZE || num_samples >= CIRCULAR_BUFFER_SIZE - (timestamp - now)) {
    result = CHANNEL_ERROR_TOO_EARLY;
  } else {
    while (num_samples > 0) {
      const uint64_t absolute_page = timestamp / IQ_PAGE_SIZE;
      const size_t page = absolute_page % IQ_PAGE_COUNT;
      const size_t offset = timestamp % IQ_PAGE_SIZE;
      const size_t count = num_samples < IQ_PAGE_SIZE - offset ? num_samples : IQ_PAGE_SIZE - offset;
      sample_t *dst = &stream->samples[page * IQ_PAGE_SIZE];
      if (stream->written_page[page] != absolute_page + 1) {
        if (count != IQ_PAGE_SIZE)
          memset(dst, 0, IQ_PAGE_SIZE * sizeof(*dst));
        stream->written_page[page] = absolute_page + 1;
      }
      memcpy(dst + offset, iq_data, count * sizeof(*dst));
      timestamp += count;
      iq_data += count;
      num_samples -= count;
    }
  }
  mutexunlock(stream->mutex);
  return result;
}

IQChannelErrorType shm_td_iq_channel_rx(ShmTDIQChannel *channel,
                                       uint64_t timestamp,
                                       uint64_t num_samples,
                                       int antenna,
                                       sample_t *iq_data)
{
  IQStream *stream = get_stream(channel, false, antenna);
  lock_stream(stream);
  const uint64_t now = channel->data->timestamp;
  IQChannelErrorType result = CHANNEL_NO_ERROR;
  if (timestamp > now || num_samples > now - timestamp) {
    result = CHANNEL_ERROR_TOO_EARLY;
  } else if (now - timestamp >= CIRCULAR_BUFFER_SIZE) {
    result = CHANNEL_ERROR_TOO_LATE;
  } else {
    while (num_samples > 0) {
      const uint64_t absolute_page = timestamp / IQ_PAGE_SIZE;
      const size_t page = absolute_page % IQ_PAGE_COUNT;
      const size_t offset = timestamp % IQ_PAGE_SIZE;
      const size_t count = num_samples < IQ_PAGE_SIZE - offset ? num_samples : IQ_PAGE_SIZE - offset;
      if (stream->written_page[page] == absolute_page + 1)
        memcpy(iq_data, &stream->samples[page * IQ_PAGE_SIZE + offset], count * sizeof(*iq_data));
      else
        memset(iq_data, 0, count * sizeof(*iq_data));
      timestamp += count;
      iq_data += count;
      num_samples -= count;
    }
  }
  mutexunlock(stream->mutex);
  return result;
}

void shm_td_iq_channel_produce_samples(ShmTDIQChannel *channel, size_t num_samples)
{
  ShmTDIQChannelData *data = channel->data;
  mutexlock(data->mutex);
  data->timestamp += num_samples;
  condbroadcast(data->cond);
  mutexunlock(data->mutex);
}

int shm_td_iq_channel_wait(ShmTDIQChannel *channel, uint64_t timestamp, uint64_t timeout_uS)
{
  ShmTDIQChannelData *data = channel->data;
  size_t current_timestamp = data->timestamp;
  if (current_timestamp >= timestamp) {
    return 0;
  }
  if (timeout_uS == 0) {
    mutexlock(data->mutex);
    while (current_timestamp < timestamp && !channel->abort) {
      condwait(data->cond, data->mutex);
      current_timestamp = data->timestamp;
    }
    mutexunlock(data->mutex);
  } else {
    struct timespec ts = {.tv_sec = 0, .tv_nsec = 0};
    if (clock_gettime(CLOCK_REALTIME, &ts) != 0) {
      fprintf(stderr, "Error: clock_gettime failed: %s\n", strerror(errno));
      return 1;
    }

    ts.tv_sec += timeout_uS / 1000000; // Convert microseconds to seconds
    ts.tv_nsec += (timeout_uS % 1000000) * 1000; // Convert remaining microseconds to nanoseconds

    mutexlock(data->mutex);
    while (current_timestamp < timestamp && !channel->abort) {
      int ret = pthread_cond_timedwait(&data->cond, &data->mutex, &ts);
      if (ret == ETIMEDOUT) {
        fprintf(stderr, "Error: Timed out waiting for samples.\n");
        mutexunlock(data->mutex);
        return 1;
      } else if (ret != 0) {
        fprintf(stderr, "Error: pthread_cond_timedwait failed: %s\n", strerror(ret));
        mutexunlock(data->mutex);
        return 1;
      } else {
        current_timestamp = data->timestamp;
      }
    }
    mutexunlock(data->mutex);
  }
  return 0;
}

uint64_t shm_td_iq_channel_get_current_sample(const ShmTDIQChannel *channel)
{
  ShmTDIQChannelData *data = channel->data;
  return data->timestamp;
}

void shm_td_iq_channel_abort(ShmTDIQChannel *channel)
{
  ShmTDIQChannelData *data = channel->data;
  mutexlock(data->mutex);
  channel->abort = true;
  condbroadcast(data->cond);
  mutexunlock(data->mutex);
}

bool shm_td_iq_channel_is_aborted(const ShmTDIQChannel *channel)
{
  return channel->abort;
}

void shm_td_iq_channel_destroy(ShmTDIQChannel *channel)
{
  ShmTDIQChannelData *data = channel->data;
  size_t total_size = mapped_size(data->num_antennas_tx, data->num_antennas_rx);
  if (channel->type == IQ_CHANNEL_TYPE_SERVER) {
    munmap(data, total_size);
    shm_unlink(channel->name);
  } else {
    munmap(data, total_size);
  }
  free(channel);
}
