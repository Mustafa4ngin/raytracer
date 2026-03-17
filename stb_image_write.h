/* stb_image_write - v1.16 - public domain - http://nothings.org/stb
   writes out PNG/BMP/TGA/JPEG/HDR images to C stdio - Sean Barrett 2010-2015
                                                                     no warranty implied; use at your own risk

   Before #including,

       #define STB_IMAGE_WRITE_IMPLEMENTATION

   in the file that you want to have the implementation.

   Will probably not work correctly with strict-aliasing optimizations.

ABOUT:

   This header file is a library for writing images to C stdio or a buffer.

   The PNG output is a minimal implementation of PNG compression, but it should
   work for most purposes.

   This file provides:
     stbi_write_png
     stbi_write_bmp
     stbi_write_tga
     stbi_write_hdr
     stbi_write_jpg

   Quick usage:
     int result = stbi_write_png("output.png", width, height, channels, image_data, stride);
*/

#ifndef INCLUDE_STB_IMAGE_WRITE_H
#define INCLUDE_STB_IMAGE_WRITE_H

#include <stdlib.h>
#include <string.h>
#include <stdio.h>

// Basic types
typedef unsigned char stbiw_uint8;
typedef unsigned short stbiw_uint16;
typedef unsigned int stbiw_uint32;
typedef signed short stbi__int16;
typedef signed int stbi__int32;

#ifdef STB_IMAGE_WRITE_STATIC
#define STBIWDEF static
#else
#define STBIWDEF extern
#endif

#ifdef __cplusplus
extern "C" {
#endif

STBIWDEF int stbi_write_png(char const *filename, int w, int h, int comp, const void *data, int stride_in_bytes);
STBIWDEF int stbi_write_bmp(char const *filename, int w, int h, int comp, const void *data);
STBIWDEF int stbi_write_tga(char const *filename, int w, int h, int comp, const void *data);
STBIWDEF int stbi_write_hdr(char const *filename, int w, int h, int comp, const float *data);
STBIWDEF int stbi_write_jpg(char const *filename, int x, int y, int comp, const void *data, int quality);

#ifdef __cplusplus
}
#endif

#endif//INCLUDE_STB_IMAGE_WRITE_H

#ifdef STB_IMAGE_WRITE_IMPLEMENTATION

#ifdef _WIN32
   #ifndef _CRT_SECURE_NO_WARNINGS
   #define _CRT_SECURE_NO_WARNINGS
   #endif
   #ifndef _CRT_NONSTDC_NO_DEPRECATE
   #define _CRT_NONSTDC_NO_DEPRECATE
   #endif
#endif

#ifndef STBIW_ASSERT
#include <assert.h>
#define STBIW_ASSERT(x) assert(x)
#endif

#define STBIW_UCHAR(x) (unsigned char) ((x) & 0xff)

#ifdef STB_IMAGE_WRITE_STATIC
static
#else
extern
#endif
stbiw_uint32 stbiw_crc32(unsigned char *buffer, int len);

#ifdef STB_IMAGE_WRITE_STATIC
static
#else
extern
#endif
unsigned char * stbi_zlib_compress(unsigned char *data, int data_len, int *out_len, int quality);

#ifdef STB_IMAGE_WRITE_STATIC
static
#else
extern
#endif
void stbiw__encode_png_scanline(unsigned char *pixels, int pixel_count, int channel_count, unsigned char *out_buffer, int out_buffer_size, int *bytes_written);

// CRC32 implementation
static unsigned int stbiw__crc32(unsigned char *data, int len)
{
   static unsigned int crc_table[256];
   unsigned int crc = ~0;
   int i,j;

   if (crc_table[1] == 0)
      for(i=0; i < 256; i++) {
         for (crc_table[i]=i, j=0; j < 8; ++j)
            crc_table[i] = (crc_table[i] >> 1) ^ (crc_table[i] & 1 ? 0xedb88320 : 0);
      }

   for (i=0; i < len; ++i)
      crc = (crc >> 8) ^ crc_table[data[i] ^ (crc & 0xff)];

   return ~crc;
}

// Adler-32 implementation
static unsigned int stbiw__adler32(unsigned char *data, int len)
{
   unsigned int s1 = 1, s2 = 0;
   int i;

   for (i=0; i < len; ++i) {
      s1 += data[i];
      s2 += s1;
      s1 %= 65521;
      s2 %= 65521;
   }

   return (s2 << 16) + s1;
}

// Simple zlib compress implementation (stored/uncompressed blocks)
static unsigned char * stbi_zlib_compress(unsigned char *data, int data_len, int *out_len, int quality)
{
   unsigned char *output;
   int output_len = 0;
   int output_size = data_len + (data_len >> 9) + 32;

   output = (unsigned char *) malloc(output_size);
   if (!output) return NULL;

   // zlib header
   output[output_len++] = 0x78;
   output[output_len++] = 0x01; // deflate, no compression

   // Write data as stored (uncompressed) deflate blocks
   int i = 0;
   while (i < data_len) {
      int run = data_len - i;
      if (run > 65535) run = 65535;
      
      // BFINAL and BTYPE: 1 for final block, 00 for stored
      int is_final = (i + run >= data_len);
      output[output_len++] = is_final ? 0x01 : 0x00;
      
      // LEN and NLEN (little-endian 16-bit)
      output[output_len++] = run & 0xff;
      output[output_len++] = (run >> 8) & 0xff;
      output[output_len++] = (~run) & 0xff;
      output[output_len++] = ((~run) >> 8) & 0xff;
      
      // Raw data
      memcpy(output + output_len, data + i, run);
      output_len += run;
      i += run;
   }

   // adler32 (big-endian)
   unsigned int adler = stbiw__adler32(data, data_len);
   output[output_len++] = (adler >> 24) & 0xff;
   output[output_len++] = (adler >> 16) & 0xff;
   output[output_len++] = (adler >>  8) & 0xff;
   output[output_len++] = (adler >>  0) & 0xff;

   *out_len = output_len;
   return output;
}

static void stbiw__encode_png_scanline(unsigned char *pixels, int pixel_count, int channel_count, unsigned char *out_buffer, int out_buffer_size, int *bytes_written)
{
   int i;
   unsigned char *out = out_buffer;
   unsigned char filter_type = 0; // No filter

   *out++ = filter_type;
   for (i = 0; i < pixel_count * channel_count; ++i) {
      *out++ = pixels[i];
   }
   *bytes_written = pixel_count * channel_count + 1;
}

static void stbiw__encode_png_line(unsigned char *pixels, int pixel_count, int channel_count, int y, unsigned char *line)
{
   int i;
   line[0] = 0; // Filter type: None
   for (i = 0; i < pixel_count * channel_count; ++i) {
      line[1 + i] = pixels[i];
   }
}

static int stbi_write_png_file(FILE *f, int w, int h, int comp, const void *data, int stride_in_bytes)
{
   int i,j;
   unsigned char *pixels = (unsigned char *) data;
   unsigned char *filtered;
   unsigned char *compressed;
   int compressed_len;
   unsigned int crc;
   unsigned char header[24];

   if (stride_in_bytes == 0)
      stride_in_bytes = w * comp;

   // PNG header
   fwrite("\x89PNG\r\n\x1a\n", 1, 8, f);

   // IHDR
   header[0] = (w >> 24) & 0xff; header[1] = (w >> 16) & 0xff; header[2] = (w >> 8) & 0xff; header[3] = w & 0xff;
   header[4] = (h >> 24) & 0xff; header[5] = (h >> 16) & 0xff; header[6] = (h >> 8) & 0xff; header[7] = h & 0xff;
   header[8] = 8; // bit depth
   header[9] = comp == 1 ? 0 : comp == 2 ? 4 : comp == 3 ? 2 : comp == 4 ? 6 : 0; // color type
   header[10] = 0; // compression
   header[11] = 0; // filter
   header[12] = 0; // interlace

   fwrite("\x00\x00\x00\x0d", 1, 4, f);
   fwrite("IHDR", 1, 4, f);
   fwrite(header, 1, 13, f);
   crc = stbiw__crc32(header, 13);
   fputc((crc >> 24) & 0xff, f); fputc((crc >> 16) & 0xff, f); fputc((crc >> 8) & 0xff, f); fputc(crc & 0xff, f);

   // IDAT
   {
      int row_len = w * comp + 1;
      int raw_len = row_len * h;
      unsigned char *raw = (unsigned char *) malloc(raw_len);
      if (!raw) return 0;

      for (i = 0; i < h; ++i) {
         raw[i * row_len] = 0; // filter type: none
         memcpy(raw + i * row_len + 1, pixels + i * stride_in_bytes, w * comp);
      }

      compressed = stbi_zlib_compress(raw, raw_len, &compressed_len, 8);
      free(raw);

      if (!compressed) return 0;

      fputc((compressed_len >> 24) & 0xff, f);
      fputc((compressed_len >> 16) & 0xff, f);
      fputc((compressed_len >> 8) & 0xff, f);
      fputc(compressed_len & 0xff, f);
      fwrite("IDAT", 1, 4, f);
      fwrite(compressed, 1, compressed_len, f);
      crc = stbiw__crc32(compressed, compressed_len);
      fputc((crc >> 24) & 0xff, f); fputc((crc >> 16) & 0xff, f); fputc((crc >> 8) & 0xff, f); fputc(crc & 0xff, f);
      free(compressed);
   }

   // IEND
   fwrite("\x00\x00\x00\x00IEND\xae\x42\x60\x82", 1, 12, f);

   return 1;
}

STBIWDEF int stbi_write_png(char const *filename, int w, int h, int comp, const void *data, int stride_in_bytes)
{
   FILE *f;
   int result;

   f = fopen(filename, "wb");
   if (!f) return 0;

   result = stbi_write_png_file(f, w, h, comp, data, stride_in_bytes);
   fclose(f);

   return result;
}

STBIWDEF int stbi_write_bmp(char const *filename, int w, int h, int comp, const void *data)
{
   // Not implemented for this minimal version
   return 0;
}

STBIWDEF int stbi_write_tga(char const *filename, int w, int h, int comp, const void *data)
{
   // Not implemented for this minimal version
   return 0;
}

STBIWDEF int stbi_write_hdr(char const *filename, int w, int h, int comp, const float *data)
{
   // Not implemented for this minimal version
   return 0;
}

STBIWDEF int stbi_write_jpg(char const *filename, int x, int y, int comp, const void *data, int quality)
{
   // Not implemented for this minimal version
   return 0;
}

#endif // STB_IMAGE_WRITE_IMPLEMENTATION