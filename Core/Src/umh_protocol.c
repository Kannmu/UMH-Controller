#include "umh_protocol.h"
#include "umh_utils.h"
#include <string.h>

/* Use unified serialization helpers from umh_utils.h */
#define read_u16_le(p)   umh_read_u16_le(p)
#define write_u16_le(p, v) umh_write_u16_le(p, v)
#define read_u32_le(p)   umh_read_u32_le(p)
#define write_u32_le(p, v) umh_write_u32_le(p, v)

#define UMH_RX_RING_MASK (UMH_PROTOCOL_RX_RING_SIZE - 1u)

_Static_assert((UMH_PROTOCOL_RX_RING_SIZE & UMH_RX_RING_MASK) == 0u,
               "RX ring size must be a power of two");

void umh_rx_ring_init(umh_rx_ring_t *ring)
{
  ring->write_index = 0u;
  ring->read_index = 0u;
  ring->dropped_bytes = 0u;
  ring->generation = 0u;
  ring->generation_start = 0u;
}

void umh_rx_ring_new_generation(umh_rx_ring_t *ring)
{
  /* Reconfiguration marks a boundary without reclaiming borrowed bytes. */
  ring->generation_start = ring->write_index;
  __atomic_store_n(&ring->generation, ring->generation + 1u, __ATOMIC_RELEASE);
}

uint32_t umh_rx_ring_free(const umh_rx_ring_t *ring)
{
  uint32_t read = __atomic_load_n(&ring->read_index, __ATOMIC_ACQUIRE);
  return UMH_PROTOCOL_RX_RING_SIZE - (ring->write_index - read);
}

uint8_t *umh_rx_ring_reserve(umh_rx_ring_t *ring, uint32_t length)
{
  uint32_t index = ring->write_index & UMH_RX_RING_MASK;
  if (length > UMH_PROTOCOL_RX_RING_SIZE - index || length > umh_rx_ring_free(ring))
    return NULL;
  return &ring->bytes[index];
}

void umh_rx_ring_publish(umh_rx_ring_t *ring, uint32_t length)
{
  __atomic_store_n(&ring->write_index, ring->write_index + length, __ATOMIC_RELEASE);
}

uint32_t umh_rx_ring_write(umh_rx_ring_t *ring, const uint8_t *data, uint32_t length)
{
  uint32_t available = umh_rx_ring_free(ring);
  uint32_t accepted = length < available ? length : available;
  uint32_t index = ring->write_index & UMH_RX_RING_MASK;
  uint32_t first = UMH_PROTOCOL_RX_RING_SIZE - index;
  if (first > accepted) first = accepted;
  memcpy(&ring->bytes[index], data, first);
  if (accepted > first) memcpy(ring->bytes, data + first, accepted - first);
  umh_rx_ring_publish(ring, accepted);
  ring->dropped_bytes += length - accepted;
  return accepted;
}

static void parser_reset(umh_protocol_parser_t *parser)
{
  parser->header_pos = 0u;
  parser->payload_pos = 0u;
  parser->expected_payload = 0u;
}

static uint8_t parser_feed_generation(umh_protocol_parser_t *parser,
                                      const uint8_t *data, uint32_t length,
                                      const volatile uint32_t *generation);

uint32_t umh_rx_ring_parse(umh_rx_ring_t *ring, umh_protocol_parser_t *parser,
                           uint32_t budget)
{
  uint32_t generation;
  uint32_t start;
  uint32_t write;
  do {
    generation = __atomic_load_n(&ring->generation, __ATOMIC_ACQUIRE);
    start = generation == parser->rx_generation ? ring->read_index : ring->generation_start;
    write = __atomic_load_n(&ring->write_index, __ATOMIC_ACQUIRE);
  } while (generation != ring->generation);

  if (generation != parser->rx_generation) {
    parser_reset(parser);
    parser->rx_generation = generation;
  }
  uint32_t count = write - start;
  if (count > budget) count = budget;
  if (count != 0u) {
    uint32_t index = start & UMH_RX_RING_MASK;
    uint32_t first = UMH_PROTOCOL_RX_RING_SIZE - index;
    if (first > count) first = count;
    if (parser_feed_generation(parser, &ring->bytes[index], first, &ring->generation) == 1u &&
        count > first)
      (void)parser_feed_generation(parser, ring->bytes, count - first, &ring->generation);
  }
  __atomic_store_n(&ring->read_index, start + count, __ATOMIC_RELEASE);
  return count;
}

static void parser_try_header(umh_protocol_parser_t *parser)
{
  const uint8_t *h = parser->header_bytes;
  if (h[0] != UMH_PROTOCOL_SYNC0 || h[1] != UMH_PROTOCOL_SYNC1 ||
      h[2] != UMH_PROTOCOL_VERSION || h[5] != UMH_PROTOCOL_HEADER_SIZE ||
      (h[4] & (uint8_t)~(UMH_FLAG_ACK_REQUIRED | UMH_FLAG_FIRST |
                         UMH_FLAG_LAST | UMH_FLAG_RESPONSE | UMH_FLAG_ERROR)) != 0u) {
    ++parser->parser_errors;
    parser->header_pos = (h[0] == UMH_PROTOCOL_SYNC0) ? 1u : 0u;
    return;
  }
  parser->frame.header.sync0 = h[0];
  parser->frame.header.sync1 = h[1];
  parser->frame.header.protocol_version = h[2];
  parser->frame.header.message_type = h[3];
  parser->frame.header.flags = h[4];
  parser->frame.header.header_length = h[5];
  parser->frame.header.payload_length = read_u16_le(&h[6]);
  parser->frame.header.transaction_id = read_u32_le(&h[8]);
  parser->frame.header.stream_sequence = read_u32_le(&h[12]);
  parser->expected_payload = parser->frame.header.payload_length;
  if (parser->expected_payload > UMH_PROTOCOL_MAX_PAYLOAD) {
    ++parser->parser_errors;
    parser_reset(parser);
    return;
  }
  parser->payload_pos = 0u;
}

uint32_t umh_protocol_parser_error_count(const umh_protocol_parser_t *parser)
{
  return parser != NULL ? parser->parser_errors : 0u;
}

void umh_protocol_parser_init(umh_protocol_parser_t *parser,
                              umh_protocol_frame_cb_t callback,
                              void *context)
{
  if (parser == NULL) return;
  memset(parser, 0, sizeof(*parser));
  parser->callback = callback;
  parser->callback_context = context;
}

static uint8_t parser_feed_generation(umh_protocol_parser_t *parser,
                                      const uint8_t *data, uint32_t length,
                                      const volatile uint32_t *generation)
{
  uint32_t i = 0u;
  if (parser == NULL || data == NULL) return 0u;
  while (i < length) {
    if (generation != NULL &&
        __atomic_load_n(generation, __ATOMIC_ACQUIRE) != parser->rx_generation) return 0u;
    /* Bulk payload fast path.  header_pos == HEADER_SIZE with a non-zero
     * expected_payload means a header has been accepted and its payload is
     * still being collected, so the rest of this chunk can be moved with
     * memcpy instead of one byte plus one comparison per iteration.  Bulk
     * transfers - block DATA, FLASH_WRITE, MOD_FEED - are almost entirely
     * payload, and they are the only place this parser sees megabytes. */
    if (parser->header_pos == UMH_PROTOCOL_HEADER_SIZE &&
        parser->expected_payload != 0u) {
      uint32_t remaining = (uint32_t)parser->expected_payload -
                           (uint32_t)parser->payload_pos;
      uint32_t available = length - i;
      uint32_t copy = remaining < available ? remaining : available;
      memcpy(&parser->frame.payload[parser->payload_pos], &data[i], copy);
      parser->payload_pos = (uint16_t)(parser->payload_pos + copy);
      i += copy;
      if (parser->payload_pos == parser->expected_payload) {
        parser->frame.payload_size = parser->expected_payload;
        if (parser->callback != NULL) {
          if (generation != NULL &&
              __atomic_load_n(generation, __ATOMIC_ACQUIRE) != parser->rx_generation)
            return 0u;
          parser->callback(&parser->frame, parser->callback_context);
        }
        parser_reset(parser);
      }
      continue;
    }

    if (parser->header_pos < UMH_PROTOCOL_HEADER_SIZE) {
      uint32_t available = (uint32_t)UMH_PROTOCOL_HEADER_SIZE -
                           (uint32_t)parser->header_pos;
      uint32_t room = length - i;
      uint32_t copy = available < room ? available : room;
      memcpy(&parser->header_bytes[parser->header_pos], &data[i], copy);
      parser->header_pos = (uint8_t)(parser->header_pos + copy);
      i += copy;
      if (parser->header_pos < UMH_PROTOCOL_HEADER_SIZE) continue;
      parser_try_header(parser);
      if (parser->header_pos != UMH_PROTOCOL_HEADER_SIZE) continue;
      if (parser->expected_payload == 0u) {
        parser->frame.payload_size = 0u;
        if (parser->callback != NULL) {
          if (generation != NULL &&
              __atomic_load_n(generation, __ATOMIC_ACQUIRE) != parser->rx_generation)
            return 0u;
          parser->callback(&parser->frame, parser->callback_context);
        }
        parser_reset(parser);
      }
      continue;
    }

    /* header_pos == HEADER_SIZE with expected_payload == 0.  parser_reset()
     * leaves header_pos at 0 and a zero-length payload is completed and reset
     * inside the header branch, so a real state machine never gets here; treat
     * it as a completed header to guarantee the loop terminates. */
    {
      parser->frame.payload_size = 0u;
      if (parser->callback != NULL) {
        if (generation != NULL &&
            __atomic_load_n(generation, __ATOMIC_ACQUIRE) != parser->rx_generation)
          return 0u;
        parser->callback(&parser->frame, parser->callback_context);
      }
      parser_reset(parser);
    }
  }
  return 1u;
}

void umh_protocol_parser_feed(umh_protocol_parser_t *parser,
                              const uint8_t *data, uint32_t length)
{
  (void)parser_feed_generation(parser, data, length, NULL);
}

uint16_t umh_protocol_encode(uint8_t message_type, uint8_t flags,
                             uint32_t transaction_id, uint32_t stream_sequence,
                             const uint8_t *payload, uint16_t payload_length,
                             uint8_t *output, uint16_t output_capacity)
{
  if (output == NULL || (payload_length != 0u && payload == NULL) ||
      payload_length > UMH_PROTOCOL_MAX_PAYLOAD ||
      output_capacity < (uint16_t)(UMH_PROTOCOL_HEADER_SIZE + payload_length)) return 0u;
  output[0] = UMH_PROTOCOL_SYNC0;
  output[1] = UMH_PROTOCOL_SYNC1;
  output[2] = UMH_PROTOCOL_VERSION;
  output[3] = message_type;
  output[4] = flags;
  output[5] = UMH_PROTOCOL_HEADER_SIZE;
  write_u16_le(&output[6], payload_length);
  write_u32_le(&output[8], transaction_id);
  write_u32_le(&output[12], stream_sequence);
  if (payload_length != 0u && payload != NULL) memcpy(&output[UMH_PROTOCOL_HEADER_SIZE], payload, payload_length);
  return (uint16_t)(UMH_PROTOCOL_HEADER_SIZE + payload_length);
}
