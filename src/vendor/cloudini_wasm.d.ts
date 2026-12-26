export interface Cloudini {
  HEAPU8: Uint8Array;
  _malloc(size: number): number;
  _free(pointer: number): void;
  _cldn_DecodeCompressedData(data: number, size: number, out: number): number;
}
declare const load: (options?: { locateFile?: () => string }) => Promise<Cloudini>;
export default load;
