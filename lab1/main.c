#include <stdio.h>
#include <stdint.h>

extern uint32_t Access_Hash(const char *pin);
extern uint32_t Clearance_Level(uint32_t hash);
extern uint32_t Lucas(uint32_t n);
extern uint32_t Salted_Checksum(const char *pin);

extern volatile uint32_t access_hash_value;
extern volatile uint32_t clearance_level_value;
extern volatile uint32_t lucas_value;
extern volatile uint32_t checksum_value;

int main(void)
{
  const char *tests[] = {
    "A9b3",
    "1234",
    "aZ0!",
    "Hello42",
    "M4"};

  unsigned int i;

  for (i = 0; i < sizeof(tests) / sizeof(tests[0]); i++)
  {
    const char *pin = tests[i];

    uint32_t hash = Access_Hash(pin);
    uint32_t level = Clearance_Level(hash);
    uint32_t code = Lucas(level);
    uint32_t checksum = Salted_Checksum(pin);

    printf("PIN: %s\n", pin);
    printf("Hash: %lu\n", hash);
    printf("Clearance Level: %lu\n", level);
    printf("Lucas Unlock Code: %lu\n", code);
    printf("Salted Checksum: 0x%02lX\n", checksum);

    printf("Stored values -> Hash=%lu, Level=%lu, Lucas=%lu, Checksum=0x%03lX\n\n",
           access_hash_value,
           clearance_level_value,
           lucas_value,
           checksum_value);
  }

  while (1)
  {
  }
}