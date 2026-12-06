// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal Android ashmem character device (/dev/ashmem).
 *
 * Mainline dropped drivers/staging/android/ashmem.c in 5.18, but Android
 * userspace that is not built for this device (GSIs) still falls back to it
 * whenever memfd is not usable.  Regions are backed by a shmem file created
 * on first mmap, as the original driver did.  Unpinning/purging is not
 * implemented: regions always stay pinned, which is what userspace sees on
 * memfd too.
 */
#include <linux/compat.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/mman.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/shmem_fs.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#define ASHMEM_NAME_LEN		256
#define ASHMEM_NAME_PREFIX	"dev/ashmem/"
#define ASHMEM_NAME_PREFIX_LEN	(sizeof(ASHMEM_NAME_PREFIX) - 1)
#define ASHMEM_FULL_NAME_LEN	(ASHMEM_NAME_LEN + ASHMEM_NAME_PREFIX_LEN)

#define ASHMEM_NOT_PURGED	0
#define ASHMEM_IS_PINNED	1

struct ashmem_pin {
	__u32 offset;
	__u32 len;
};

#define __ASHMEMIOC		0x77
#define ASHMEM_SET_NAME		_IOW(__ASHMEMIOC, 1, char[ASHMEM_NAME_LEN])
#define ASHMEM_GET_NAME		_IOR(__ASHMEMIOC, 2, char[ASHMEM_NAME_LEN])
#define ASHMEM_SET_SIZE		_IOW(__ASHMEMIOC, 3, size_t)
#define ASHMEM_GET_SIZE		_IO(__ASHMEMIOC, 4)
#define ASHMEM_SET_PROT_MASK	_IOW(__ASHMEMIOC, 5, unsigned long)
#define ASHMEM_GET_PROT_MASK	_IO(__ASHMEMIOC, 6)
#define ASHMEM_PIN		_IOW(__ASHMEMIOC, 7, struct ashmem_pin)
#define ASHMEM_UNPIN		_IOW(__ASHMEMIOC, 8, struct ashmem_pin)
#define ASHMEM_GET_PIN_STATUS	_IO(__ASHMEMIOC, 9)
#define ASHMEM_PURGE_ALL_CACHES	_IO(__ASHMEMIOC, 10)
#define ASHMEM_GET_FILE_ID	_IOR(__ASHMEMIOC, 11, unsigned long)
#ifdef CONFIG_COMPAT
#define COMPAT_ASHMEM_SET_SIZE		_IOW(__ASHMEMIOC, 3, compat_size_t)
#define COMPAT_ASHMEM_SET_PROT_MASK	_IOW(__ASHMEMIOC, 5, unsigned int)
#endif

#define PROT_MASK (PROT_EXEC | PROT_READ | PROT_WRITE)

struct ashmem_area {
	struct mutex lock;
	char name[ASHMEM_FULL_NAME_LEN];
	size_t size;
	unsigned long prot_mask;
	struct file *file;	/* shmem backing, set on first mmap */
};

static int ashmem_open(struct inode *inode, struct file *file)
{
	struct ashmem_area *asma;
	int ret;

	ret = generic_file_open(inode, file);
	if (ret)
		return ret;

	asma = kzalloc(sizeof(*asma), GFP_KERNEL);
	if (!asma)
		return -ENOMEM;

	mutex_init(&asma->lock);
	memcpy(asma->name, ASHMEM_NAME_PREFIX, ASHMEM_NAME_PREFIX_LEN);
	asma->prot_mask = PROT_MASK;
	file->private_data = asma;
	return 0;
}

static int ashmem_release(struct inode *inode, struct file *file)
{
	struct ashmem_area *asma = file->private_data;

	if (asma->file)
		fput(asma->file);
	kfree(asma);
	return 0;
}

static loff_t ashmem_llseek(struct file *file, loff_t offset, int origin)
{
	struct ashmem_area *asma = file->private_data;
	loff_t ret;

	mutex_lock(&asma->lock);
	if (!asma->file) {
		ret = asma->size ? -EBADF : -EINVAL;
		goto out;
	}
	ret = vfs_llseek(asma->file, offset, origin);
	if (ret >= 0)
		file->f_pos = asma->file->f_pos;
out:
	mutex_unlock(&asma->lock);
	return ret;
}

static ssize_t ashmem_read_iter(struct kiocb *iocb, struct iov_iter *iter)
{
	struct ashmem_area *asma = iocb->ki_filp->private_data;
	ssize_t ret;

	mutex_lock(&asma->lock);
	if (!asma->size) {
		ret = 0;
		goto out;
	}
	if (!asma->file) {
		ret = -EBADF;
		goto out;
	}
	ret = vfs_iter_read(asma->file, iter, &iocb->ki_pos, 0);
	if (ret >= 0)
		asma->file->f_pos = iocb->ki_pos;
out:
	mutex_unlock(&asma->lock);
	return ret;
}

static int ashmem_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct ashmem_area *asma = file->private_data;
	unsigned long allowed;
	int ret = 0;

	mutex_lock(&asma->lock);

	if (!asma->size) {
		ret = -EINVAL;
		goto out;
	}
	if (vma->vm_end - vma->vm_start > PAGE_ALIGN(asma->size)) {
		ret = -EINVAL;
		goto out;
	}

	allowed = calc_vm_prot_bits(asma->prot_mask, 0);
	if ((vma->vm_flags & ~allowed) & (VM_READ | VM_WRITE | VM_EXEC)) {
		ret = -EPERM;
		goto out;
	}
	vm_flags_clear(vma, (~allowed & (VM_READ | VM_WRITE | VM_EXEC)) << 4);

	if (!asma->file) {
		const char *name = asma->name[ASHMEM_NAME_PREFIX_LEN] ?
			asma->name : ASHMEM_NAME_PREFIX "ashmem";
		struct file *vmfile;

		vmfile = shmem_file_setup(name, asma->size, vma->flags);
		if (IS_ERR(vmfile)) {
			ret = PTR_ERR(vmfile);
			goto out;
		}
		vmfile->f_mode |= FMODE_LSEEK;
		asma->file = vmfile;
	}

	if (vma->vm_flags & VM_SHARED) {
		vma_set_file(vma, asma->file);
		ret = vfs_mmap(asma->file, vma);
	} else {
		vma_set_anonymous(vma);
	}
out:
	mutex_unlock(&asma->lock);
	return ret;
}

static long set_name(struct ashmem_area *asma, void __user *name)
{
	char local[ASHMEM_NAME_LEN];
	long len;

	len = strncpy_from_user(local, name, ASHMEM_NAME_LEN);
	if (len < 0)
		return len;
	local[ASHMEM_NAME_LEN - 1] = '\0';

	mutex_lock(&asma->lock);
	if (asma->file) {
		mutex_unlock(&asma->lock);
		return -EINVAL;
	}
	strscpy(asma->name + ASHMEM_NAME_PREFIX_LEN, local, ASHMEM_NAME_LEN);
	mutex_unlock(&asma->lock);
	return 0;
}

static long get_name(struct ashmem_area *asma, void __user *name)
{
	char local[ASHMEM_NAME_LEN];
	size_t len;

	mutex_lock(&asma->lock);
	if (asma->name[ASHMEM_NAME_PREFIX_LEN])
		strscpy(local, asma->name + ASHMEM_NAME_PREFIX_LEN, sizeof(local));
	else
		strscpy(local, "dev/ashmem", sizeof(local));
	mutex_unlock(&asma->lock);

	len = strlen(local) + 1;
	return copy_to_user(name, local, len) ? -EFAULT : 0;
}

static long set_prot_mask(struct ashmem_area *asma, unsigned long prot)
{
	long ret = 0;

	mutex_lock(&asma->lock);
	/* Only allow removing permissions. */
	if ((asma->prot_mask & prot) != prot)
		ret = -EINVAL;
	else
		asma->prot_mask = prot;
	mutex_unlock(&asma->lock);
	return ret;
}

static long ashmem_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct ashmem_area *asma = file->private_data;
	long ret;

	switch (cmd) {
	case ASHMEM_SET_NAME:
		return set_name(asma, (void __user *)arg);
	case ASHMEM_GET_NAME:
		return get_name(asma, (void __user *)arg);
	case ASHMEM_SET_SIZE:
		mutex_lock(&asma->lock);
		if (asma->file || arg > MAX_LFS_FILESIZE) {
			ret = -EINVAL;
		} else {
			asma->size = arg;
			ret = 0;
		}
		mutex_unlock(&asma->lock);
		return ret;
	case ASHMEM_GET_SIZE:
		return asma->size;
	case ASHMEM_SET_PROT_MASK:
		return set_prot_mask(asma, arg);
	case ASHMEM_GET_PROT_MASK:
		return asma->prot_mask;
	case ASHMEM_PIN:
		return ASHMEM_NOT_PURGED;
	case ASHMEM_UNPIN:
		return 0;
	case ASHMEM_GET_PIN_STATUS:
		return ASHMEM_IS_PINNED;
	case ASHMEM_PURGE_ALL_CACHES:
		return capable(CAP_SYS_ADMIN) ? 0 : -EPERM;
	case ASHMEM_GET_FILE_ID: {
		unsigned long ino;

		mutex_lock(&asma->lock);
		ino = asma->file ? file_inode(asma->file)->i_ino :
				   file_inode(file)->i_ino;
		mutex_unlock(&asma->lock);
		return copy_to_user((void __user *)arg, &ino, sizeof(ino)) ?
			-EFAULT : 0;
	}
	}
	return -ENOTTY;
}

#ifdef CONFIG_COMPAT
static long compat_ashmem_ioctl(struct file *file, unsigned int cmd,
				unsigned long arg)
{
	switch (cmd) {
	case COMPAT_ASHMEM_SET_SIZE:
		cmd = ASHMEM_SET_SIZE;
		break;
	case COMPAT_ASHMEM_SET_PROT_MASK:
		cmd = ASHMEM_SET_PROT_MASK;
		break;
	}
	return ashmem_ioctl(file, cmd, arg);
}
#endif

static const struct file_operations ashmem_fops = {
	.owner = THIS_MODULE,
	.open = ashmem_open,
	.release = ashmem_release,
	.read_iter = ashmem_read_iter,
	.llseek = ashmem_llseek,
	.mmap = ashmem_mmap,
	.unlocked_ioctl = ashmem_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = compat_ashmem_ioctl,
#endif
};

static struct miscdevice ashmem_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "ashmem",
	.fops = &ashmem_fops,
};

module_misc_device(ashmem_misc);

MODULE_DESCRIPTION("Android ashmem character device backed by shmem");
MODULE_LICENSE("GPL");
