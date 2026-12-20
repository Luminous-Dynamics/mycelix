// Copyright (C) 2024-2026 Tristan Stoltz / Luminous Dynamics
// SPDX-License-Identifier: AGPL-3.0-or-later

import { describe, expect, it, beforeEach } from 'vitest';
import {
  ALGORITHM_IDS,
  PQCKeyManager,
  PQCSignatureService,
  SignedMessageBridge,
  canonicalAlgorithm,
  estimateSignatureSize,
  getRecommendedAlgorithm,
  isAlgorithmSecure,
  resetPQCSingletons,
  configurePQCProvider,
  getPQCKeyManager,
  getPQCSignatureService,
  getSignedMessageBridge,
  type PQCAlgorithm,
  type PQCPrimitiveProvider,
} from '../../src/bridge/pqc-signatures.js';
import { hmac, constantTimeEqual } from '../../src/security/index.js';

class TestOnlyHmacProvider implements PQCPrimitiveProvider {
  readonly providerId = 'unit-test-only-hmac';
  readonly assuranceLevel = 'test-only' as const;

  supports(algorithm: PQCAlgorithm): boolean {
    return algorithm === 'ML-DSA-65';
  }

  generateKeyPair(algorithm: PQCAlgorithm) {
    if (!this.supports(algorithm)) throw new Error('unsupported test algorithm');
    const testSecret = new Uint8Array(32).fill(0x5a);
    // This symmetric fixture deliberately is NOT a public-key scheme.
    return { publicKey: testSecret, privateKey: testSecret };
  }

  async sign(_algorithm: PQCAlgorithm, privateKey: Uint8Array, message: Uint8Array) {
    return hmac(privateKey, message);
  }

  async verify(_algorithm: PQCAlgorithm, publicKey: Uint8Array, message: Uint8Array, signature: Uint8Array) {
    return constantTimeEqual(await hmac(publicKey, message), signature);
  }
}

class BlockingTestOnlyHmacProvider extends TestOnlyHmacProvider {
  private resolveStarted!: () => void;
  private releaseGate!: () => void;
  readonly verificationStarted: Promise<void>;
  private readonly verificationGate: Promise<void>;

  constructor() {
    super();
    this.verificationStarted = new Promise((resolve) => {
      this.resolveStarted = () => resolve();
    });
    this.verificationGate = new Promise((resolve) => {
      this.releaseGate = () => resolve();
    });
  }

  releaseVerification(): void {
    this.releaseGate();
  }

  override async verify(
    algorithm: PQCAlgorithm,
    publicKey: Uint8Array,
    message: Uint8Array,
    signature: Uint8Array
  ): Promise<boolean> {
    this.resolveStarted();
    await this.verificationGate;
    return super.verify(algorithm, publicKey, message, signature);
  }
}

describe('PQC provider boundary (test-only primitive)', () => {
  let provider: TestOnlyHmacProvider;
  let manager: PQCKeyManager;
  let service: PQCSignatureService;

  beforeEach(() => {
    provider = new TestOnlyHmacProvider();
    manager = new PQCKeyManager(provider, { allowTestOnlyProvider: true });
    service = new PQCSignatureService(manager, provider, { allowTestOnlyProvider: true });
  });

  it('rejects an injected test-only provider unless the test opt-in is explicit', () => {
    const unapprovedManager = new PQCKeyManager(provider);
    expect(() => unapprovedManager.generateKeyPair('ML-DSA-65', 'did:test:alice'))
      .toThrow(/Test-only cryptographic providers are disabled by default/);
    expect(() => configurePQCProvider(provider))
      .toThrow(/requires allowTestOnlyProvider/);
  });

  it('requires an explicit provider before generating key material', () => {
    expect(() => new PQCKeyManager().generateKeyPair()).toThrow(/No reviewed cryptographic provider/);
  });

  it('requires an explicit provider before signing', async () => {
    const pair = {
      publicKey: new Uint8Array([1]),
      privateKey: new Uint8Array([2]),
      algorithm: 'ML-DSA-65' as const,
      keyId: 'unconfigured-key',
      createdAt: Date.now(),
    };
    await expect(new PQCSignatureService().sign('payload', pair, 'did:test:alice'))
      .rejects.toThrow(/No reviewed cryptographic provider/);
  });

  it('fails closed when verification has no provider', async () => {
    const signature = {
      signature: new Uint8Array([1]),
      algorithm: 'ML-DSA-65' as const,
      keyId: 'key-1',
      signerDid: 'did:test:alice',
      signedAt: Date.now(),
      contentHash: '0'.repeat(64),
      nonce: 'nonce-1',
      protocolVersion: 2 as const,
    };
    const result = await new PQCSignatureService().verify('payload', signature);
    expect(result.valid).toBe(false);
    expect(result.verificationStatus).toBe('unavailable');
  });

  it('creates and verifies signatures only through the injected provider', async () => {
    const pair = manager.generateKeyPair('ML-DSA-65', 'did:test:alice');
    manager.registerKey(pair.keyId, pair.publicKey, pair.algorithm, 'did:test:alice', 'governance');
    const signed = await service.sign('payload', pair, 'did:test:alice');
    const result = await service.verify('payload', signed);
    expect(result.valid).toBe(true);
    expect(result.verificationStatus).toBe('verified');
    expect(result.providerId).toBe('unit-test-only-hmac');
    expect(result.assuranceLevel).toBe('test-only');
  });

  it('rejects truthy non-boolean provider verification results', async () => {
    const malformedProvider = new TestOnlyHmacProvider();
    (malformedProvider as any).verify = async () => 'true';
    const malformedManager = new PQCKeyManager(malformedProvider, { allowTestOnlyProvider: true });
    const malformedService = new PQCSignatureService(
      malformedManager,
      malformedProvider,
      { allowTestOnlyProvider: true }
    );
    const pair = malformedManager.generateKeyPair('ML-DSA-65', 'did:test:alice');
    malformedManager.registerKey(pair.keyId, pair.publicKey, pair.algorithm, 'did:test:alice', 'governance');
    const signed = await malformedService.sign('payload', pair, 'did:test:alice');
    const result = await malformedService.verify('payload', signed);
    expect(result.valid).toBe(false);
    expect(result.failureReason).toMatch(/verification failed/);
  });

  it('requires provider.supports to return literal true', () => {
    const malformedProvider = new TestOnlyHmacProvider();
    (malformedProvider as any).supports = () => 'true';
    const malformedManager = new PQCKeyManager(
      malformedProvider,
      { allowTestOnlyProvider: true }
    );
    expect(() => malformedManager.generateKeyPair('ML-DSA-65', 'did:test:alice'))
      .toThrow(/does not support/);
  });

  it('freezes the explicit test-only opt-in configuration', () => {
    const options = { allowTestOnlyProvider: true };
    const configured = new PQCKeyManager(provider, options);
    options.allowTestOnlyProvider = false;
    expect(configured.providerOptions.allowTestOnlyProvider).toBe(true);
    expect(Object.isFrozen(configured.providerOptions)).toBe(true);
  });

  it('rejects a modified signature rather than reporting valid', async () => {
    const pair = manager.generateKeyPair('ML-DSA-65', 'did:test:alice');
    manager.registerKey(pair.keyId, pair.publicKey, pair.algorithm, 'did:test:alice', 'governance');
    const signed = await service.sign('payload', pair, 'did:test:alice');
    signed.signature[0] ^= 0xff;
    const result = await service.verify('payload', signed);
    expect(result.valid).toBe(false);
    expect(result.failureReason).toMatch(/verification failed/);
  });

  it('rejects tampered content', async () => {
    const pair = manager.generateKeyPair('ML-DSA-65', 'did:test:alice');
    manager.registerKey(pair.keyId, pair.publicKey, pair.algorithm, 'did:test:alice', 'governance');
    const signed = await service.sign('original', pair, 'did:test:alice');
    const result = await service.verify('tampered', signed);
    expect(result.valid).toBe(false);
    expect(result.failureReason).toMatch(/Content hash mismatch/);
  });

  it('rejects a concurrent replay while the first verification is pending', async () => {
    const blockingProvider = new BlockingTestOnlyHmacProvider();
    const blockingManager = new PQCKeyManager(
      blockingProvider,
      { allowTestOnlyProvider: true }
    );
    const blockingService = new PQCSignatureService(
      blockingManager,
      blockingProvider,
      { allowTestOnlyProvider: true }
    );
    const pair = blockingManager.generateKeyPair('ML-DSA-65', 'did:test:alice');
    blockingManager.registerKey(
      pair.keyId,
      pair.publicKey,
      pair.algorithm,
      'did:test:alice',
      'governance'
    );
    const signed = await blockingService.sign('payload', pair, 'did:test:alice');

    const firstVerification = blockingService.verify('payload', signed);
    await blockingProvider.verificationStarted;

    const duplicate = await blockingService.verify('payload', signed);
    expect(duplicate.valid).toBe(false);
    expect(duplicate.failureReason).toMatch(/Nonce already used/);

    blockingProvider.releaseVerification();
    expect((await firstVerification).valid).toBe(true);
  });

  it('rejects replay after a successful verification', async () => {
    const pair = manager.generateKeyPair('ML-DSA-65', 'did:test:alice');
    manager.registerKey(pair.keyId, pair.publicKey, pair.algorithm, 'did:test:alice', 'governance');
    const signed = await service.sign('payload', pair, 'did:test:alice');
    expect((await service.verify('payload', signed)).valid).toBe(true);
    const replay = await service.verify('payload', signed);
    expect(replay.valid).toBe(false);
    expect(replay.failureReason).toMatch(/Nonce already used/);
  });

  it('does not drop replay history by clearing the entire cache', () => {
    const serviceWithShortWindow = new PQCSignatureService(manager, provider, { allowTestOnlyProvider: true });
    serviceWithShortWindow.setNonceWindow(1);
    expect(() => serviceWithShortWindow.setNonceWindow(0)).toThrow(/positive/);
  });

  it('retains revoked and expired public-key records for historical assessment', () => {
    const pair = manager.generateKeyPair('ML-DSA-65', 'did:test:alice', 1);
    manager.registerKey(pair.keyId, pair.publicKey, pair.algorithm, 'did:test:alice', 'governance', pair.expiresAt);
    manager.revokeKey(pair.keyId, 'compromised');
    expect(manager.cleanup()).toBe(0);
    expect(manager.getKey(pair.keyId)?.revoked).toBe(true);
    expect(manager.getKeysByDid('did:test:alice')).toHaveLength(1);
  });

  it('rejects pre-standard aliases rather than relabeling them as FIPS algorithms', () => {
    for (const legacy of ['Dilithium3', 'Dilithium5', 'Falcon512', 'SPHINCS+', 'Hybrid-Ed25519-Dilithium3'] as PQCAlgorithm[]) {
      expect(() => canonicalAlgorithm(legacy)).toThrow(/cannot be relabeled/);
      expect(isAlgorithmSecure(legacy)).toBe(false);
    }
  });

  it('does not assign Falcon or pre-standard aliases the ML-DSA algorithm id', () => {
    expect(ALGORITHM_IDS['ML-DSA-65']).toBe(0xf001);
    expect(ALGORITHM_IDS['Falcon512']).toBeUndefined();
    expect(ALGORITHM_IDS['Dilithium3']).toBeUndefined();
  });

  it('does not report KEM sizes as signature sizes', () => {
    expect(() => estimateSignatureSize('ML-KEM-768')).toThrow(/No standardized signature size/);
    expect(() => estimateSignatureSize('Falcon512')).toThrow(/No standardized signature size/);
  });

  it('reports only standardized PQ signature families as post-quantum signature algorithms', () => {
    expect(isAlgorithmSecure('ML-DSA-65')).toBe(true);
    expect(isAlgorithmSecure('ML-DSA-87')).toBe(true);
    expect(isAlgorithmSecure('SLH-DSA-SHA2-128s')).toBe(true);
    expect(isAlgorithmSecure('Ed25519')).toBe(false);
    expect(isAlgorithmSecure('ML-KEM-768')).toBe(false);
    expect(isAlgorithmSecure('Hybrid-Ed25519-ML-DSA-65')).toBe(false);
  });

  it('uses reviewed defaults for recommendation only, not as implementation claims', () => {
    expect(getRecommendedAlgorithm('standard')).toBe('ML-DSA-65');
    expect(getRecommendedAlgorithm('high')).toBe('ML-DSA-87');
    expect(getRecommendedAlgorithm('maximum')).toBe('SLH-DSA-SHA2-128s');
  });
});

describe('SignedMessageBridge', () => {
  it('fails closed without an injected provider', () => {
    const bridge = new SignedMessageBridge();
    expect(() => bridge.generateHappKeyPair('governance', 'did:test:gov')).toThrow(/No reviewed cryptographic provider/);
  });

  it('signs canonical message bodies and rejects an outer signer mismatch', async () => {
    const provider = new TestOnlyHmacProvider();
    const manager = new PQCKeyManager(provider, { allowTestOnlyProvider: true });
    const service = new PQCSignatureService(manager, provider);
    const bridge = new SignedMessageBridge(service);
    bridge.generateHappKeyPair('governance', 'did:test:gov');
    const message = {
      id: 'msg-1',
      type: 'reputation_update' as const,
      sourceHapp: 'governance' as const,
      targetHapp: 'finance' as const,
      payload: { z: 1, a: 2 },
      timestamp: Date.now(),
    };
    const signed = await bridge.signMessage(message, 'did:test:gov');
    const result = await bridge.verifyMessage(signed);
    expect(result.valid).toBe(true);
    const tampered = { ...signed, signerDid: 'did:test:attacker' };
    const rejected = await bridge.verifyMessage(tampered);
    expect(rejected.valid).toBe(false);
    expect(rejected.failureReason).toMatch(/Outer signer DID/);
  });

  it('configures singleton provider only before first singleton use', () => {
    resetPQCSingletons();
    configurePQCProvider(new TestOnlyHmacProvider(), { allowTestOnlyProvider: true });
    const manager = getPQCKeyManager();
    expect(manager.primitiveProvider?.providerId).toBe('unit-test-only-hmac');
    expect(getPQCSignatureService()).toBe(getPQCSignatureService());
    expect(getSignedMessageBridge()).toBe(getSignedMessageBridge());
    expect(() => configurePQCProvider(new TestOnlyHmacProvider())).toThrow(/Reset PQC singletons/);
    resetPQCSingletons();
  });
});
