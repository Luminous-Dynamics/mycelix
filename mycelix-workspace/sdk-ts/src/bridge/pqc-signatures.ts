// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later
// Commercial licensing: see COMMERCIAL_LICENSE.md at repository root
/**
 * Cross-hApp signature envelope and provider boundary.
 *
 * IMPORTANT: this module deliberately ships NO cryptographic implementation.
 * Applications must inject a reviewed provider backed by a real signature
 * implementation. The previous HMAC demo implementation generated unrelated
 * public/private byte strings and accepted failed signature comparisons. It
 * must not be used as a cryptographic primitive.
 */

import {
  hashHex,
  secureUUID,
  SecurityError,
  SecurityErrorCode,
} from '../security/index.js';

import type { BridgeMessage, HappId } from './cross-happ.js';

type CrossHappMessage<T = unknown> = BridgeMessage<T>;

const SIGNATURE_PROTOCOL_VERSION = 2 as const;
const NONCE_WINDOW_MS = 5 * 60 * 1000;
const MAX_TRACKED_NONCES = 100_000;

export type PQCAlgorithm =
  | 'Ed25519'
  | 'ML-DSA-65'
  | 'ML-DSA-87'
  | 'SLH-DSA-SHA2-128s'
  | 'SLH-DSA-SHAKE-128s'
  | 'Hybrid-Ed25519-ML-DSA-65'
  | 'ML-KEM-768'
  | 'ML-KEM-1024'
  // Historical identifiers retained for decoding/migration only. They are
  // NOT aliases for the final FIPS algorithms.
  | 'Dilithium3'
  | 'Dilithium5'
  | 'Falcon512'
  | 'SPHINCS+'
  | 'Hybrid-Ed25519-Dilithium3';

export type SignatureStrength = 'standard' | 'high' | 'maximum';
export type ProviderAssuranceLevel = 'production' | 'test-only';

export interface PQCProviderOptions {
  /**
   * Explicitly permit a provider labeled test-only. This must be enabled only
   * by isolated test harnesses; default application construction rejects it.
   */
  allowTestOnlyProvider?: boolean;
}

export interface PQCKeyMaterial {
  publicKey: Uint8Array;
  privateKey: Uint8Array;
}

/**
 * Adapter contract for a real cryptographic implementation.
 *
 * Production adapters must:
 * - use a reviewed implementation of the exact named algorithm/parameter set;
 * - reject unsupported algorithms rather than silently substituting another;
 * - validate public/private key encodings before use;
 * - bind signatures to the supplied transcript bytes exactly;
 * - return false for every malformed or invalid signature.
 *
 * "test-only" providers are for unit tests and MUST NOT be wired into deployed
 * applications. This interface alone does not certify an implementation.
 */
export interface PQCPrimitiveProvider {
  readonly providerId: string;
  readonly assuranceLevel: ProviderAssuranceLevel;
  supports(algorithm: PQCAlgorithm): boolean;
  generateKeyPair(algorithm: PQCAlgorithm): PQCKeyMaterial;
  sign(
    algorithm: PQCAlgorithm,
    privateKey: Uint8Array,
    message: Uint8Array
  ): Uint8Array | Promise<Uint8Array>;
  verify(
    algorithm: PQCAlgorithm,
    publicKey: Uint8Array,
    message: Uint8Array,
    signature: Uint8Array
  ): boolean | Promise<boolean>;
}

export interface PQCKeyPair extends PQCKeyMaterial {
  algorithm: PQCAlgorithm;
  keyId: string;
  createdAt: number;
  expiresAt?: number;
  ownerDid?: string;
}

export interface PQCSignature {
  signature: Uint8Array;
  algorithm: PQCAlgorithm;
  keyId: string;
  signerDid: string;
  signedAt: number;
  contentHash: string;
  nonce: string;
  /** Version 2 uses length-prefixed, domain-separated signature transcripts. */
  protocolVersion: 2;
}

export interface SignatureVerificationResult {
  valid: boolean;
  keyId: string;
  signerDid: string;
  algorithm: PQCAlgorithm;
  verifiedAt: number;
  failureReason?: string;
  warnings?: string[];
  verificationStatus?: 'verified' | 'rejected' | 'unavailable';
  providerId?: string;
  assuranceLevel?: ProviderAssuranceLevel;
}

export interface SignedCrossHappMessage<T = unknown> extends CrossHappMessage<T> {
  signature: PQCSignature;
  signerDid: string;
}

export interface RegisteredKey {
  keyId: string;
  publicKey: Uint8Array;
  algorithm: PQCAlgorithm;
  ownerDid: string;
  happId: HappId;
  registeredAt: number;
  expiresAt?: number;
  revoked: boolean;
  revokedAt?: number;
  revokedReason?: string;
}

const STANDARD_SIGNATURE_ALGORITHMS = new Set<PQCAlgorithm>([
  'Ed25519',
  'ML-DSA-65',
  'ML-DSA-87',
  'SLH-DSA-SHA2-128s',
  'SLH-DSA-SHAKE-128s',
]);

const HISTORICAL_ALGORITHMS = new Set<PQCAlgorithm>([
  'Dilithium3',
  'Dilithium5',
  'Falcon512',
  'SPHINCS+',
  'Hybrid-Ed25519-Dilithium3',
]);

function assertSignatureAlgorithm(algorithm: PQCAlgorithm): PQCAlgorithm {
  if (HISTORICAL_ALGORITHMS.has(algorithm)) {
    throw new SecurityError(
      `Historical algorithm identifier '${algorithm}' cannot be relabeled as a FIPS algorithm. Reissue keys and migrate using an explicit, reviewed profile.`,
      SecurityErrorCode.INVALID_SIGNATURE
    );
  }
  if (!STANDARD_SIGNATURE_ALGORITHMS.has(algorithm)) {
    throw new SecurityError(
      `'${algorithm}' is not a supported signature algorithm in this profile.`,
      SecurityErrorCode.INVALID_SIGNATURE
    );
  }
  return algorithm;
}

/**
 * Canonicalization is intentionally not a compatibility alias map.
 * Pre-standardization Dilithium, Falcon and SPHINCS+ names are not silently
 * converted into ML-DSA or SLH-DSA identifiers.
 */
export function canonicalAlgorithm(algorithm: PQCAlgorithm): PQCAlgorithm {
  return assertSignatureAlgorithm(algorithm);
}

function requireProvider(
  provider: PQCPrimitiveProvider | undefined,
  algorithm: PQCAlgorithm,
  allowTestOnlyProvider = false
): PQCPrimitiveProvider {
  if (!provider) {
    throw new SecurityError(
      'No reviewed cryptographic provider is configured; refusing to simulate a signature.',
      SecurityErrorCode.INVALID_SIGNATURE
    );
  }
  if (
    typeof provider.providerId !== 'string' ||
    provider.providerId.trim().length === 0 ||
    provider.supports(algorithm) !== true
  ) {
    throw new SecurityError(
      `Cryptographic provider '${provider.providerId || 'unknown'}' does not support ${algorithm}.`,
      SecurityErrorCode.INVALID_SIGNATURE
    );
  }
  if (provider.assuranceLevel !== 'production' && provider.assuranceLevel !== 'test-only') {
    throw new SecurityError(
      'Cryptographic provider has an invalid assurance level.',
      SecurityErrorCode.INVALID_SIGNATURE
    );
  }
  if (provider.assuranceLevel === 'test-only' && !allowTestOnlyProvider) {
    throw new SecurityError(
      'Test-only cryptographic providers are disabled by default; explicitly enable them only in isolated tests.',
      SecurityErrorCode.INVALID_SIGNATURE
    );
  }
  return provider;
}

function cloneBytes(bytes: Uint8Array): Uint8Array {
  return new Uint8Array(bytes);
}

function appendLengthPrefixed(out: number[], bytes: Uint8Array): void {
  if (bytes.length > 0xffff_ffff) {
    throw new SecurityError('Signature transcript field is too large.', SecurityErrorCode.INVALID_SIGNATURE);
  }
  const n = bytes.length;
  out.push((n >>> 24) & 0xff, (n >>> 16) & 0xff, (n >>> 8) & 0xff, n & 0xff);
  for (const byte of bytes) out.push(byte);
}

function signatureTranscript(signature: Pick<
  PQCSignature,
  'protocolVersion' | 'algorithm' | 'keyId' | 'signerDid' | 'signedAt' | 'contentHash' | 'nonce'
>): Uint8Array {
  const encoder = new TextEncoder();
  const fields = [
    'mycelix-cross-happ-signature',
    String(signature.protocolVersion),
    signature.algorithm,
    signature.keyId,
    signature.signerDid,
    String(signature.signedAt),
    signature.contentHash,
    signature.nonce,
  ];
  const out: number[] = [];
  for (const field of fields) appendLengthPrefixed(out, encoder.encode(field));
  return new Uint8Array(out);
}

/** RFC 8785-style constrained canonical JSON for the signed BridgeMessage body. */
function canonicalJson(value: unknown, seen = new Set<object>()): string {
  if (value === null || typeof value === 'string' || typeof value === 'boolean') {
    return JSON.stringify(value);
  }
  if (typeof value === 'number') {
    if (!Number.isFinite(value)) throw new TypeError('Signed message JSON cannot contain non-finite numbers.');
    return JSON.stringify(value);
  }
  if (Array.isArray(value)) {
    if (seen.has(value)) throw new TypeError('Signed message JSON cannot contain cycles.');
    seen.add(value);
    const result = '[' + value.map((item) => canonicalJson(item, seen)).join(',') + ']';
    seen.delete(value);
    return result;
  }
  if (typeof value === 'object') {
    const object = value as Record<string, unknown>;
    if (seen.has(object)) throw new TypeError('Signed message JSON cannot contain cycles.');
    const prototype = Object.getPrototypeOf(object);
    if (prototype !== Object.prototype && prototype !== null) {
      throw new TypeError('Signed message JSON accepts only plain objects.');
    }
    seen.add(object);
    const entries = Object.keys(object)
      .filter((key) => object[key] !== undefined)
      .sort()
      .map((key) => JSON.stringify(key) + ':' + canonicalJson(object[key], seen));
    seen.delete(object);
    return '{' + entries.join(',') + '}';
  }
  throw new TypeError(`Unsupported signed message JSON value: ${typeof value}`);
}

function serializeBridgeMessage<T>(message: CrossHappMessage<T>): string {
  return canonicalJson({
    id: message.id,
    type: message.type,
    sourceHapp: message.sourceHapp,
    targetHapp: message.targetHapp,
    payload: message.payload,
    timestamp: message.timestamp,
    correlationId: message.correlationId,
    replyTo: message.replyTo,
  });
}

function failedVerification(
  signature: PQCSignature,
  reason: string,
  verifiedAt = Date.now(),
  status: 'rejected' | 'unavailable' = 'rejected',
  provider?: PQCPrimitiveProvider
): SignatureVerificationResult {
  return {
    valid: false,
    keyId: signature.keyId,
    signerDid: signature.signerDid,
    algorithm: signature.algorithm,
    verifiedAt,
    failureReason: reason,
    verificationStatus: status,
    providerId: provider?.providerId,
    assuranceLevel: provider?.assuranceLevel,
  };
}

export class PQCKeyManager {
  private keys = new Map<string, RegisteredKey>();
  private didToKeys = new Map<string, Set<string>>();
  private happToKeys = new Map<HappId, Set<string>>();

  readonly primitiveProvider?: PQCPrimitiveProvider;
  readonly providerOptions: PQCProviderOptions;

  constructor(
    primitiveProvider?: PQCPrimitiveProvider,
    providerOptions: PQCProviderOptions = {}
  ) {
    this.primitiveProvider = primitiveProvider;
    this.providerOptions = Object.freeze({ ...providerOptions });
  }

  generateKeyPair(
    algorithm: PQCAlgorithm = 'ML-DSA-65',
    ownerDid?: string,
    ttlMs?: number
  ): PQCKeyPair {
    const canonical = assertSignatureAlgorithm(algorithm);
    const provider = requireProvider(
      this.primitiveProvider,
      canonical,
      this.providerOptions.allowTestOnlyProvider === true
    );
    if (ttlMs !== undefined && (!Number.isFinite(ttlMs) || ttlMs <= 0)) {
      throw new TypeError('ttlMs must be a positive finite number.');
    }
    const material = provider.generateKeyPair(canonical);
    if (!(material.publicKey instanceof Uint8Array) ||
        !(material.privateKey instanceof Uint8Array) ||
        material.publicKey.length === 0 || material.privateKey.length === 0) {
      throw new SecurityError('Provider returned malformed key material.', SecurityErrorCode.INVALID_SIGNATURE);
    }
    const createdAt = Date.now();
    return {
      publicKey: cloneBytes(material.publicKey),
      privateKey: cloneBytes(material.privateKey),
      algorithm: canonical,
      keyId: `sig-${canonical.toLowerCase()}-${secureUUID()}`,
      createdAt,
      expiresAt: ttlMs === undefined ? undefined : createdAt + ttlMs,
      ownerDid,
    };
  }

  registerKey(
    keyId: string,
    publicKey: Uint8Array,
    algorithm: PQCAlgorithm,
    ownerDid: string,
    happId: HappId,
    expiresAt?: number
  ): RegisteredKey {
    const canonical = assertSignatureAlgorithm(algorithm);
    if (!keyId.trim() || !ownerDid.trim() || !(publicKey instanceof Uint8Array) || publicKey.length === 0) {
      throw new TypeError('keyId, ownerDid and non-empty public key are required.');
    }
    if (expiresAt !== undefined && !Number.isFinite(expiresAt)) {
      throw new TypeError('expiresAt must be a finite timestamp.');
    }
    if (this.keys.has(keyId)) {
      throw new SecurityError(`Key ${keyId} is already registered`, SecurityErrorCode.INVALID_SIGNATURE);
    }
    const entry: RegisteredKey = {
      keyId,
      publicKey: cloneBytes(publicKey),
      algorithm: canonical,
      ownerDid,
      happId,
      registeredAt: Date.now(),
      expiresAt,
      revoked: false,
    };
    this.keys.set(keyId, entry);
    if (!this.didToKeys.has(ownerDid)) this.didToKeys.set(ownerDid, new Set());
    this.didToKeys.get(ownerDid)!.add(keyId);
    if (!this.happToKeys.has(happId)) this.happToKeys.set(happId, new Set());
    this.happToKeys.get(happId)!.add(keyId);
    return { ...entry, publicKey: cloneBytes(entry.publicKey) };
  }

  getKey(keyId: string): RegisteredKey | null {
    const key = this.keys.get(keyId);
    return key ? { ...key, publicKey: cloneBytes(key.publicKey) } : null;
  }

  getKeysByDid(did: string): RegisteredKey[] {
    return Array.from(this.didToKeys.get(did) ?? [])
      .map((id) => this.getKey(id))
      .filter((key): key is RegisteredKey => key !== null);
  }

  getKeysByHapp(happId: HappId): RegisteredKey[] {
    return Array.from(this.happToKeys.get(happId) ?? [])
      .map((id) => this.getKey(id))
      .filter((key): key is RegisteredKey => key !== null);
  }

  isKeyValid(keyId: string, now = Date.now()): boolean {
    const key = this.keys.get(keyId);
    return !!key && !key.revoked && (key.expiresAt === undefined || now <= key.expiresAt);
  }

  revokeKey(keyId: string, reason?: string): boolean {
    const key = this.keys.get(keyId);
    if (!key) return false;
    if (!key.revoked) {
      key.revoked = true;
      key.revokedAt = Date.now();
      key.revokedReason = reason;
    }
    return true;
  }

  /**
   * Historical public keys are evidence. This in-memory manager intentionally
   * does not delete expired/revoked keys; durable retention belongs to the
   * application’s archival policy.
   */
  cleanup(): number {
    return 0;
  }

  get keyCount(): number {
    return this.keys.size;
  }

  /** Test utility only. Production registries must preserve their audit history. */
  clear(): void {
    this.keys.clear();
    this.didToKeys.clear();
    this.happToKeys.clear();
  }
}

export class PQCSignatureService {
  private readonly provider?: PQCPrimitiveProvider;
  private readonly allowTestOnlyProvider: boolean;
  private readonly usedNonces = new Map<string, number>();
  private nonceWindowMs = NONCE_WINDOW_MS;

  constructor(
    private readonly keyManager: PQCKeyManager = new PQCKeyManager(),
    provider?: PQCPrimitiveProvider,
    options: PQCProviderOptions = {}
  ) {
    this.provider = provider ?? keyManager.primitiveProvider;
    this.allowTestOnlyProvider =
      options.allowTestOnlyProvider ?? keyManager.providerOptions.allowTestOnlyProvider ?? false;
  }

  getKeyManager(): PQCKeyManager {
    return this.keyManager;
  }

  async sign(
    data: string | Uint8Array,
    keyPair: PQCKeyPair,
    signerDid: string
  ): Promise<PQCSignature> {
    const algorithm = assertSignatureAlgorithm(keyPair.algorithm);
    const provider = requireProvider(this.provider, algorithm, this.allowTestOnlyProvider);
    if (keyPair.ownerDid && keyPair.ownerDid !== signerDid) {
      throw new SecurityError('Signer DID does not match key-pair owner.', SecurityErrorCode.INVALID_SIGNATURE);
    }
    if (!keyPair.keyId || !(keyPair.privateKey instanceof Uint8Array) || keyPair.privateKey.length === 0) {
      throw new SecurityError('Malformed key pair.', SecurityErrorCode.INVALID_SIGNATURE);
    }
    const dataBytes = typeof data === 'string' ? new TextEncoder().encode(data) : cloneBytes(data);
    const contentHash = await hashHex(dataBytes);
    const signature: PQCSignature = {
      signature: new Uint8Array(),
      algorithm,
      keyId: keyPair.keyId,
      signerDid,
      signedAt: Date.now(),
      contentHash,
      nonce: secureUUID(),
      protocolVersion: SIGNATURE_PROTOCOL_VERSION,
    };
    const raw = await provider.sign(algorithm, cloneBytes(keyPair.privateKey), signatureTranscript(signature));
    if (!(raw instanceof Uint8Array) || raw.length === 0) {
      throw new SecurityError('Cryptographic provider returned an empty or malformed signature.', SecurityErrorCode.INVALID_SIGNATURE);
    }
    signature.signature = cloneBytes(raw);
    return signature;
  }

  async verify(
    data: string | Uint8Array,
    signature: PQCSignature
  ): Promise<SignatureVerificationResult> {
    const now = Date.now();
    let algorithm: PQCAlgorithm;
    try {
      algorithm = assertSignatureAlgorithm(signature.algorithm);
    } catch (error) {
      return failedVerification(signature, error instanceof Error ? error.message : 'Unsupported algorithm.', now);
    }
    if (signature.protocolVersion !== SIGNATURE_PROTOCOL_VERSION) {
      return failedVerification(signature, 'Unsupported or legacy signature envelope version.', now);
    }

    let provider: PQCPrimitiveProvider;
    try {
      provider = requireProvider(this.provider, algorithm, this.allowTestOnlyProvider);
    } catch (error) {
      return failedVerification(
        signature,
        error instanceof Error ? error.message : 'Cryptographic provider unavailable.',
        now,
        'unavailable'
      );
    }

    const registeredKey = this.keyManager.getKey(signature.keyId);
    if (!registeredKey) return failedVerification(signature, 'Key not registered.', now, 'rejected', provider);
    if (registeredKey.revoked) {
      return failedVerification(signature, `Key revoked: ${registeredKey.revokedReason || 'no reason provided'}.`, now, 'rejected', provider);
    }
    if (registeredKey.expiresAt !== undefined && now > registeredKey.expiresAt) {
      return failedVerification(signature, 'Key expired.', now, 'rejected', provider);
    }
    if (registeredKey.algorithm !== algorithm) {
      return failedVerification(signature, `Algorithm mismatch: expected ${registeredKey.algorithm}, got ${algorithm}.`, now, 'rejected', provider);
    }
    if (registeredKey.ownerDid !== signature.signerDid) {
      return failedVerification(signature, 'Signer DID does not match key owner.', now, 'rejected', provider);
    }
    if (!signature.nonce || !signature.keyId || !Number.isFinite(signature.signedAt) ||
        !/^[0-9a-f]{64}$/i.test(signature.contentHash) ||
        !(signature.signature instanceof Uint8Array) || signature.signature.length === 0) {
      return failedVerification(signature, 'Malformed signature envelope.', now, 'rejected', provider);
    }

    const age = now - signature.signedAt;
    if (age > this.nonceWindowMs) {
      return failedVerification(signature, `Signature too old: ${Math.round(age / 1000)}s.`, now, 'rejected', provider);
    }
    if (age < -60_000) {
      return failedVerification(signature, 'Signature timestamp is too far in the future.', now, 'rejected', provider);
    }

    const dataBytes = typeof data === 'string' ? new TextEncoder().encode(data) : cloneBytes(data);
    const computedHash = await hashHex(dataBytes);
    if (computedHash !== signature.contentHash) {
      return failedVerification(signature, 'Content hash mismatch.', now, 'rejected', provider);
    }

    this.cleanupNonces(now);
    const nonceKey = `${signature.keyId}:${signature.nonce}`;
    if (this.usedNonces.has(nonceKey)) {
      return failedVerification(signature, 'Nonce already used (possible replay attack).', now, 'rejected', provider);
    }
    if (this.usedNonces.size >= MAX_TRACKED_NONCES) {
      return failedVerification(signature, 'Replay-protection capacity exhausted; refusing verification.', now, 'unavailable', provider);
    }

    // Reserve before awaiting the provider so concurrent duplicate submissions
    // cannot both pass the replay check. Invalid signatures release the slot.
    this.usedNonces.set(nonceKey, Number.POSITIVE_INFINITY);
    let valid = false;
    try {
      const providerResult = await provider.verify(
        algorithm,
        cloneBytes(registeredKey.publicKey),
        signatureTranscript(signature),
        cloneBytes(signature.signature)
      );
      // Do not let JS truthiness convert malformed provider output into an
      // accepted signature. Only the literal boolean true is a verification.
      valid = providerResult === true;
    } catch {
      valid = false;
    }
    if (!valid) {
      this.usedNonces.delete(nonceKey);
      return failedVerification(signature, 'Cryptographic signature verification failed.', now, 'rejected', provider);
    }

    this.usedNonces.set(nonceKey, now + this.nonceWindowMs);
    return {
      valid: true,
      keyId: signature.keyId,
      signerDid: signature.signerDid,
      algorithm,
      verifiedAt: now,
      verificationStatus: 'verified',
      providerId: provider.providerId,
      assuranceLevel: provider.assuranceLevel,
    };
  }

  cleanupNonces(now = Date.now()): void {
    for (const [nonce, expiresAt] of this.usedNonces) {
      if (expiresAt !== Number.POSITIVE_INFINITY && expiresAt <= now) {
        this.usedNonces.delete(nonce);
      }
    }
  }

  setNonceWindow(ms: number): void {
    if (!Number.isFinite(ms) || ms <= 0) throw new TypeError('Nonce window must be positive.');
    this.nonceWindowMs = ms;
  }
}

export class SignedMessageBridge {
  private readonly happKeyPairs = new Map<HappId, PQCKeyPair>();

  constructor(private readonly signatureService: PQCSignatureService = new PQCSignatureService()) {}

  registerHappKeyPair(happId: HappId, keyPair: PQCKeyPair, signerDid: string): void {
    if (keyPair.ownerDid && keyPair.ownerDid !== signerDid) {
      throw new SecurityError('Signer DID does not match key-pair owner.', SecurityErrorCode.INVALID_SIGNATURE);
    }
    this.signatureService.getKeyManager().registerKey(
      keyPair.keyId,
      keyPair.publicKey,
      keyPair.algorithm,
      signerDid,
      happId,
      keyPair.expiresAt
    );
    this.happKeyPairs.set(happId, {
      ...keyPair,
      publicKey: cloneBytes(keyPair.publicKey),
      privateKey: cloneBytes(keyPair.privateKey),
    });
  }

  generateHappKeyPair(
    happId: HappId,
    signerDid: string,
    algorithm: PQCAlgorithm = 'ML-DSA-65'
  ): PQCKeyPair {
    const keyPair = this.signatureService.getKeyManager().generateKeyPair(algorithm, signerDid);
    this.registerHappKeyPair(happId, keyPair, signerDid);
    return keyPair;
  }

  async signMessage<T>(message: CrossHappMessage<T>, signerDid: string): Promise<SignedCrossHappMessage<T>> {
    const keyPair = this.happKeyPairs.get(message.sourceHapp);
    if (!keyPair) {
      throw new SecurityError(
        `No key pair registered for hApp: ${message.sourceHapp}`,
        SecurityErrorCode.INVALID_SIGNATURE
      );
    }
    const signedData = serializeBridgeMessage(message);
    const signature = await this.signatureService.sign(signedData, keyPair, signerDid);
    return { ...message, signature, signerDid };
  }

  async verifyMessage<T>(message: SignedCrossHappMessage<T>): Promise<SignatureVerificationResult> {
    if (message.signerDid !== message.signature.signerDid) {
      return failedVerification(message.signature, 'Outer signer DID does not match signed signer DID.');
    }
    return this.signatureService.verify(serializeBridgeMessage(message), message.signature);
  }

  getSignatureService(): PQCSignatureService {
    return this.signatureService;
  }

  getRegisteredHapps(): HappId[] {
    return Array.from(this.happKeyPairs.keys());
  }
}

let configuredProvider: PQCPrimitiveProvider | undefined;
let configuredProviderOptions: PQCProviderOptions = {};
let sharedKeyManager: PQCKeyManager | null = null;
let sharedSignatureService: PQCSignatureService | null = null;
let sharedMessageBridge: SignedMessageBridge | null = null;

/** Configure the provider before first use of the singleton factories. */
export function configurePQCProvider(
  provider: PQCPrimitiveProvider,
  options: PQCProviderOptions = {}
): void {
  if (sharedKeyManager || sharedSignatureService || sharedMessageBridge) {
    throw new Error('Reset PQC singletons before changing the configured provider.');
  }
  if (!provider.providerId || !['production', 'test-only'].includes(provider.assuranceLevel)) {
    throw new TypeError('Invalid PQC provider descriptor.');
  }
  if (provider.assuranceLevel === 'test-only' && options.allowTestOnlyProvider !== true) {
    throw new SecurityError(
      'Configuring a test-only provider requires allowTestOnlyProvider: true.',
      SecurityErrorCode.INVALID_SIGNATURE
    );
  }
  configuredProvider = provider;
  configuredProviderOptions = Object.freeze({ ...options });
}

export function getPQCKeyManager(): PQCKeyManager {
  if (!sharedKeyManager) sharedKeyManager = new PQCKeyManager(configuredProvider, configuredProviderOptions);
  return sharedKeyManager;
}

export function getPQCSignatureService(): PQCSignatureService {
  if (!sharedSignatureService) {
    sharedSignatureService = new PQCSignatureService(
      getPQCKeyManager(),
      configuredProvider,
      configuredProviderOptions
    );
  }
  return sharedSignatureService;
}

export function getSignedMessageBridge(): SignedMessageBridge {
  if (!sharedMessageBridge) sharedMessageBridge = new SignedMessageBridge(getPQCSignatureService());
  return sharedMessageBridge;
}

export function resetPQCSingletons(): void {
  sharedKeyManager = null;
  sharedSignatureService = null;
  sharedMessageBridge = null;
  configuredProvider = undefined;
  configuredProviderOptions = {};
}

export function getRecommendedAlgorithm(strength: SignatureStrength): PQCAlgorithm {
  switch (strength) {
    case 'standard': return 'ML-DSA-65';
    case 'high': return 'ML-DSA-87';
    case 'maximum': return 'SLH-DSA-SHA2-128s';
    default: return 'ML-DSA-65';
  }
}

/**
 * Whether this is a FIPS-standardized post-quantum signature algorithm.
 * This does not certify the provider, key custody, parameter validation,
 * side-channel resistance, or deployment configuration. ML-KEM is a KEM,
 * Ed25519 is classical, and hybrid profiles require their own reviewed spec.
 */
export function isAlgorithmSecure(algorithm: PQCAlgorithm): boolean {
  return algorithm === 'ML-DSA-65' ||
    algorithm === 'ML-DSA-87' ||
    algorithm === 'SLH-DSA-SHA2-128s' ||
    algorithm === 'SLH-DSA-SHAKE-128s';
}

export function estimateSignatureSize(algorithm: PQCAlgorithm): number {
  const sizes: Partial<Record<PQCAlgorithm, number>> = {
    Ed25519: 64,
    'ML-DSA-65': 3309,
    'ML-DSA-87': 4627,
    'SLH-DSA-SHA2-128s': 7856,
    'SLH-DSA-SHAKE-128s': 7856,
  };
  const size = sizes[algorithm];
  if (size === undefined) {
    throw new TypeError(`No standardized signature size is defined for '${algorithm}'.`);
  }
  return size;
}

export const ALGORITHM_IDS: Readonly<Partial<Record<PQCAlgorithm, number>>> = Object.freeze({
  Ed25519: 0xed01,
  'ML-DSA-65': 0xf001,
  'ML-DSA-87': 0xf002,
  'SLH-DSA-SHA2-128s': 0xf003,
  'SLH-DSA-SHAKE-128s': 0xf004,
});

/**
 * These are Mycelix-local protocol identifiers, not registered IANA
 * COSE/JOSE algorithm numbers or multicodec allocations.
 */
