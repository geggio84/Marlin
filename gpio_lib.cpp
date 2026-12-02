#include <stdint.h>
#include <unistd.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <getopt.h>
#include <fcntl.h>
#include <sys/types.h>
#include <dirent.h>
#include <errno.h>
#include <sys/ioctl.h>
#include <linux/types.h>
#include "gpio_lib.h"

/*
 * GPIO numbers used in pins.h are "legacy" AM335x numbers: bank * 32 + offset
 * (see the GPIO() macro). Recent kernels allocate the sysfs GPIO chip bases
 * dynamically (e.g. bank 1 = gpiochip560 instead of gpiochip32), so the legacy
 * number has to be translated to the actual sysfs number at runtime.
 *
 * The SoC GPIO banks are identified by their gpiochip label "gpio-<first>-<last>",
 * where <first> is the legacy number of the bank's first line. If a bank is not
 * found, the legacy numbering (base = bank * 32) is used as fallback, which
 * keeps older kernels working.
 */
#define GPIO_SYSFS_DIR		"/sys/class/gpio"
#define GPIO_LINES_PER_BANK	32
#define GPIO_BANKS		4

static int gpio_bank_base[GPIO_BANKS];
static bool gpio_bases_loaded = false;

static int read_int_attr(const char *path, const char *fmt, int *a, int *b)
{
	FILE *f = fopen(path, "r");
	int n;

	if (!f)
		return 0;
	n = b ? fscanf(f, fmt, a, b) : fscanf(f, fmt, a);
	fclose(f);
	return n;
}

static void gpio_load_bank_bases()
{
	char path[512];
	struct dirent *ent;
	DIR *dir;

	for (int i = 0; i < GPIO_BANKS; i++)
		gpio_bank_base[i] = i * GPIO_LINES_PER_BANK;

	gpio_bases_loaded = true;

	dir = opendir(GPIO_SYSFS_DIR);
	if (!dir) {
		perror("gpio: can't open " GPIO_SYSFS_DIR);
		return;
	}

	while ((ent = readdir(dir)) != NULL) {
		int first, last, base, bank;

		if (strncmp(ent->d_name, "gpiochip", 8) != 0)
			continue;

		snprintf(path, sizeof(path), GPIO_SYSFS_DIR "/%s/label", ent->d_name);
		if (read_int_attr(path, "gpio-%d-%d", &first, &last) != 2)
			continue;
		if (first < 0 || first % GPIO_LINES_PER_BANK != 0)
			continue;
		bank = first / GPIO_LINES_PER_BANK;
		if (bank >= GPIO_BANKS)
			continue;

		snprintf(path, sizeof(path), GPIO_SYSFS_DIR "/%s/base", ent->d_name);
		if (read_int_attr(path, "%d", &base, NULL) != 1)
			continue;

		gpio_bank_base[bank] = base;
	}

	closedir(dir);
}

/* Translate a legacy GPIO number (bank * 32 + offset) to the sysfs number */
static int gpio_sysfs_nr(int gpio_nr)
{
	int bank;

	if (gpio_nr < 0)
		return gpio_nr;

	if (!gpio_bases_loaded)
		gpio_load_bank_bases();

	bank = gpio_nr / GPIO_LINES_PER_BANK;
	if (bank >= GPIO_BANKS)
		return gpio_nr;

	return gpio_bank_base[bank] + (gpio_nr % GPIO_LINES_PER_BANK);
}

static void write_sysfs(const char *path, const char *val)
{
	int fd = open(path, O_WRONLY);

	if (fd < 0) {
		fprintf(stderr, "gpio: can't open %s: %s\n", path, strerror(errno));
		return;
	}
	if (write(fd, val, strlen(val)) < 0)
		fprintf(stderr, "gpio: can't write '%s' to %s: %s\n", val, path, strerror(errno));
	close(fd);
}

static void sysfs_export(int sysfs_nr)
{
	char buf[32];

	snprintf(buf, sizeof(buf), "%d", sysfs_nr);
	write_sysfs(GPIO_SYSFS_DIR "/export", buf);
}

static void sysfs_check_exported(int sysfs_nr)
{
	char buf[256];
	DIR* dir;

	snprintf(buf, sizeof(buf), GPIO_SYSFS_DIR "/gpio%d", sysfs_nr);
	dir = opendir(buf);

	if (dir)
		/* Directory exists. */
		closedir(dir);
	else
		sysfs_export(sysfs_nr);
}

static void sysfs_set_value(int sysfs_nr, PIN_VALUE value)
{
	char buf[256];

	sysfs_check_exported(sysfs_nr);
	snprintf(buf, sizeof(buf), GPIO_SYSFS_DIR "/gpio%d/value", sysfs_nr);

	write_sysfs(buf, (value == LOW) ? "0" : "1");
}

void gpio_check_exported(int gpio_nr)
{
	sysfs_check_exported(gpio_sysfs_nr(gpio_nr));
}

void export_gpio(int gpio_nr)
{
	sysfs_export(gpio_sysfs_nr(gpio_nr));
}

void unexport_gpio(int gpio_nr)
{
	char buf[32];

	snprintf(buf, sizeof(buf), "%d", gpio_sysfs_nr(gpio_nr));
	write_sysfs(GPIO_SYSFS_DIR "/unexport", buf);
}

void set_gpio_output(int gpio_nr, PIN_VALUE value)
{
	char buf[256];
	int sysfs_nr = gpio_sysfs_nr(gpio_nr);

	sysfs_check_exported(sysfs_nr);
	snprintf(buf, sizeof(buf), GPIO_SYSFS_DIR "/gpio%d/direction", sysfs_nr);

	// Set out direction
	write_sysfs(buf, "out");

	sysfs_set_value(sysfs_nr, value);
}

void set_gpio_input(int gpio_nr)
{
	char buf[256];
	int sysfs_nr = gpio_sysfs_nr(gpio_nr);

	sysfs_check_exported(sysfs_nr);
	snprintf(buf, sizeof(buf), GPIO_SYSFS_DIR "/gpio%d/direction", sysfs_nr);

	// Set in direction
	write_sysfs(buf, "in");
}

void set_gpio_value(int gpio_nr, PIN_VALUE value)
{
	sysfs_set_value(gpio_sysfs_nr(gpio_nr), value);
}

int get_gpio_value(int gpio_nr)
{
	int fd;
	char buf[256];
	char value = '0';
	int sysfs_nr = gpio_sysfs_nr(gpio_nr);

	sysfs_check_exported(sysfs_nr);
	snprintf(buf, sizeof(buf), GPIO_SYSFS_DIR "/gpio%d/value", sysfs_nr);

	fd = open(buf, O_RDONLY);
	if (fd < 0) {
		fprintf(stderr, "gpio: can't open %s: %s\n", buf, strerror(errno));
		return LOW;
	}

	if (read(fd, &value, 1) != 1)
		fprintf(stderr, "gpio: can't read %s: %s\n", buf, strerror(errno));

	close(fd);

	return (value == '1') ? HIGH : LOW;
}
