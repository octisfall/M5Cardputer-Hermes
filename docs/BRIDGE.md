# Hermes bridge protocol

The firmware appends the routes below to the configured HTTPS base URL and sends an `Authorization: Bearer <device-token>` header. The device token is stored in ESP32 preferences. The URL is provided at build time through `HERMES_BRIDGE_URL`.

| Request | Purpose and response |
| --- | --- |
| `GET /cardputer/v1/notes/{id}` | Poll a saved note. Return 404 for an unknown ID or a JSON status for a known note. |
| `POST /cardputer/v1/notes/{id}` | Accept a WAV recording as `audio/wav`. |
| `POST /cardputer/v1/text/{id}` | Accept JSON with a `text` field. Poll the same ID with the notes route. |
| `GET /cardputer/v1/events?since={id}` | Return the event list starting after the most recent event ID. |
| `GET /cardputer/v1/tts/{id}` | Return the reply as a 16-bit mono PCM WAV stream. |
| `POST /cardputer/v1/voice` | Accept an IMA ADPCM WAV turn and return the spoken reply as `audio/mpeg`. |

IDs are 16 hexadecimal characters. Note uploads may send an `X-Cardputer-Session` header for conversation continuity. JSON note statuses use `status`, with `transcript`, `reply`, and `session` when available. `dispatching` can include a transcript. `ready` and `error` include the final reply.
