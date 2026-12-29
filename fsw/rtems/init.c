/* RTEMS yapılandırması, görevler ve kuyruklar. Uçuş mantığı burada değil, fsw-core'dadır. */
#include <fcntl.h>
#include <stddef.h>
#include <termios.h>

#include <rtems.h>
#include <rtems/bspIo.h>
#include <rtems/console.h>

/* Rust'taki görev gövdeleri (src/lib.rs). */
RTEMS_NO_RETURN void fsw_link(rtems_task_argument fd);
RTEMS_NO_RETURN void fsw_adcs(rtems_task_argument unused);
RTEMS_NO_RETURN void fsw_fdir(rtems_task_argument unused);
RTEMS_NO_RETURN void fsw_eps(rtems_task_argument unused);
RTEMS_NO_RETURN void fsw_tmtc(rtems_task_argument unused);

/* Rust'ın çağırdığı yardımcılar. */
RTEMS_NO_RETURN void fsw_fatal(const char *text, size_t len);
void fsw_send(uint32_t queue, const void *message, size_t size);
void fsw_receive(uint32_t queue, void *message, size_t size, uint32_t timeout_ms);

/* src/lib.rs içindeki QUEUE_COUNT ve MESSAGE_SIZE ile aynı olmalı. */
#define QUEUE_COUNT 8
#define MESSAGE_SIZE 1024

#define TASK_ATTRIBUTES RTEMS_FLOATING_POINT
#define TLS_SIZE RTEMS_ALIGN_UP(1024, RTEMS_TASK_STORAGE_ALIGNMENT)
#define STORAGE_SIZE RTEMS_TASK_STORAGE_SIZE(TLS_SIZE + 32 * 1024, TASK_ATTRIBUTES)

/* Küçük sayı yüksek önceliktir. Hızlı görev önceliklidir (hız-monotonik); eşit hızda güç önce. */
static const struct {
  rtems_name name;
  rtems_task_priority priority;
  rtems_task_entry entry;
} tasks[] = {
  { rtems_build_name('L', 'I', 'N', 'K'), 10, fsw_link },
  { rtems_build_name('A', 'D', 'C', 'S'), 20, fsw_adcs },
  { rtems_build_name('F', 'D', 'I', 'R'), 30, fsw_fdir },
  { rtems_build_name('E', 'P', 'S', ' '), 35, fsw_eps },
  { rtems_build_name('T', 'M', 'T', 'C'), 40, fsw_tmtc },
};

#define TASK_COUNT RTEMS_ARRAY_SIZE(tasks)

/* Görev yığınları ve kuyruklar durağandır; çalışırken bellek ayrılmaz. */
RTEMS_ALIGNED(RTEMS_TASK_STORAGE_ALIGNMENT)
static char task_storage[TASK_COUNT][STORAGE_SIZE];
static RTEMS_MESSAGE_QUEUE_BUFFER(MESSAGE_SIZE) queue_storage[QUEUE_COUNT][1];
static rtems_id queues[QUEUE_COUNT];
/* Kuyrukta beklerken çıkan hatada hangi görevin takıldığını söyler. */
static const char *const queue_errors[QUEUE_COUNT] = {
  "ADCS girdisi", "ADCS yanıtı", "FDIR girdisi", "FDIR yanıtı",
  "EPS girdisi", "EPS yanıtı", "TMTC girdisi", "TMTC yanıtı",
};

static void check(rtems_status_code sc, const char *what)
{
  if (sc != RTEMS_SUCCESSFUL) {
    char name[5] = "?";

    (void) rtems_object_get_name(RTEMS_SELF, sizeof(name), name);
    printk("\nFSW [%s] %s: %s\n", name, what, rtems_status_text(sc));
    rtems_fatal(RTEMS_FATAL_SOURCE_APPLICATION, sc);
  }
}

void fsw_fatal(const char *text, size_t len)
{
  char name[5] = "?";

  (void) rtems_object_get_name(RTEMS_SELF, sizeof(name), name);
  printk("\nFSW PANIC [%s]: %.*s\n", name, (int) len, text);
  rtems_fatal(RTEMS_FATAL_SOURCE_APPLICATION, 1);
}

void fsw_send(uint32_t queue, const void *message, size_t size)
{
  check(rtems_message_queue_send(queues[queue], message, size), queue_errors[queue]);
}

/* `timeout_ms` 0 ise süresiz bekler. */
void fsw_receive(uint32_t queue, void *message, size_t size, uint32_t timeout_ms)
{
  size_t received = 0;

  check(
    rtems_message_queue_receive(
      queues[queue],
      message,
      &received,
      RTEMS_WAIT,
      timeout_ms == 0 ? RTEMS_NO_TIMEOUT : RTEMS_MILLISECONDS_TO_TICKS(timeout_ms)
    ),
    queue_errors[queue]
  );
  check(received == size ? RTEMS_SUCCESSFUL : RTEMS_INVALID_SIZE, queue_errors[queue]);
}

static int open_link(void)
{
  struct termios term;
  int fd = open(CONSOLE_DEVICE_NAME, O_RDWR);

  if (fd < 0 || tcgetattr(fd, &term) != 0) {
    rtems_fatal(RTEMS_FATAL_SOURCE_APPLICATION, 2);
  }
  /* Ham kip: satır düzenleme ve \n dönüşümü ikili çerçeveleri bozar. */
  cfmakeraw(&term);
  term.c_cc[VMIN] = 1;
  term.c_cc[VTIME] = 0;
  if (tcsetattr(fd, TCSANOW, &term) != 0) {
    rtems_fatal(RTEMS_FATAL_SOURCE_APPLICATION, 3);
  }
  return fd;
}

static rtems_task Init(rtems_task_argument arg)
{
  int fd;
  size_t i;

  (void) arg;
  printk("CubeSat FSW: RTEMS %s\n", rtems_get_version_string());
  fd = open_link();

  for (i = 0; i < QUEUE_COUNT; ++i) {
    const rtems_message_queue_config config = {
      .name = rtems_build_name('Q', 'U', 'E', '0' + i),
      .maximum_pending_messages = 1,
      .maximum_message_size = MESSAGE_SIZE,
      .storage_area = queue_storage[i],
      .storage_size = sizeof(queue_storage[i]),
      .attributes = RTEMS_DEFAULT_ATTRIBUTES,
    };

    check(rtems_message_queue_construct(&config, &queues[i]), "kuyruk kurulamadı");
  }

  /* Init en yüksek önceliktedir; görevler ancak hepsi kurulup Init bitince çalışır. */
  for (i = 0; i < TASK_COUNT; ++i) {
    const rtems_task_config config = {
      .name = tasks[i].name,
      .initial_priority = tasks[i].priority,
      .storage_area = task_storage[i],
      .storage_size = sizeof(task_storage[i]),
      .maximum_thread_local_storage_size = TLS_SIZE,
      .initial_modes = RTEMS_DEFAULT_MODES,
      .attributes = TASK_ATTRIBUTES,
    };
    rtems_id id;

    check(rtems_task_construct(&config, &id), "görev kurulamadı");
    check(rtems_task_start(id, tasks[i].entry, (rtems_task_argument) fd), "görev başlatılamadı");
  }
  rtems_task_exit();
}

#define CONFIGURE_APPLICATION_NEEDS_CLOCK_DRIVER
#define CONFIGURE_APPLICATION_NEEDS_CONSOLE_DRIVER
/* Konsol yoklamalı olduğu için okuma en çok bir adım bekler. 100 µs, QEMU'da kilitli adımı
 * 1 ms'ye göre iki kat hızlandırır; gerçek kartta kesmeli konsol ve 1 ms yeterlidir. */
#define CONFIGURE_MICROSECONDS_PER_TICK 100
#define CONFIGURE_MAXIMUM_FILE_DESCRIPTORS 4
/* Beş uçuş görevi ve Init. */
#define CONFIGURE_MAXIMUM_TASKS 6
#define CONFIGURE_MINIMUM_TASKS_WITH_USER_PROVIDED_STORAGE 5
#define CONFIGURE_MAXIMUM_MESSAGE_QUEUES QUEUE_COUNT
#define CONFIGURE_STACK_CHECKER_ENABLED
#define CONFIGURE_RTEMS_INIT_TASKS_TABLE
#define CONFIGURE_INIT_TASK_ATTRIBUTES TASK_ATTRIBUTES
#define CONFIGURE_INIT
#include <rtems/confdefs.h>
